"""Compare four fresh directed carryon requests and an obstructed side exit."""
import json
import os

import pytest

from g10_planes.integration.support.held_scene import s20_model
from g10_planes.integration.support.held_trial import prepare_inputs, run_one
from g10_planes.integration.support.rest_check import isolated_checks
from g10_planes.integration.support.workload import sizes

ACTIVE = os.getenv('HELD_RUN') == 'rest'
if ACTIVE:
    from test_joint_operation_endpoints_native import native_stack


@pytest.mark.skipif(not ACTIVE, reason='requires local native verification services')
@pytest.mark.parametrize('native_stack', [s20_model() if ACTIVE else None], indirect=True, ids=['S20'])
def test_four_directions_and_blocked_exit(native_stack):
    workload = (('WDH', 0), ('DWH', 90), ('WHD', 180), ('HWD', 90), ('WHD', 180))
    with isolated_checks(native_stack) as native:
        initial, cases = prepare_inputs(native, sizes())
        results = []
        for i, direction in enumerate(workload):
            label = f'{i:03}-carryon-{direction[0]}-{direction[1]}'
            result = run_one(native, initial, cases['carryon'], direction, label,
                             fault='blocked_retreat' if i == 4 else None)
            with (native_stack.directory/'results.jsonl').open('a') as stream:
                stream.write(json.dumps(result, allow_nan=False)+'\n')
            print(label, result['reason'], result.get('verify_s'), result['wall_s'], flush=True)
            results.append(result)
    for row in results:
        assert row['planned'] and row['verify_s'] <= 2 and row['prepare_s'] <= 35
        assert row['wall_s']-row['prepare_s'] <= 60
        assert row['release_count'] == row['retained_count'] == 1
    assert all(row['complete'] for row in results[:-1])
    last = results[-1]
    assert not last['complete'] and last['state'] == 'released_pending_verification'
    assert last['reason'] == 'revalidate_place_retreat_rejected'


@pytest.fixture
def stationary_carry():
    from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
    knots = tuple(JointKnot((q,)*6, (0.,)*6, (0.,)*6, (), stamp)
                  for q, stamp in ((0., 0), (.01, 213456789), (.02, 411111111)))
    return OperationLeg('carry', 'carry', 'check', 'world', 1, OPERATION_JOINTS, knots)


def test_split_only_at_stationary_middle_and_keep_original(stationary_carry):
    from dataclasses import replace
    from g10_planes.integration.support.rest_check import split_carry

    leg = stationary_carry
    knots = leg.knots
    first, last = split_carry(leg)
    assert first.knots[-1].positions == last.knots[0].positions == knots[1].positions
    assert last.knots[0].time_from_start_ns == 0
    assert last.knots[1].time_from_start_ns + first.knots[1].time_from_start_ns == 411111111
    assert split_carry(first) is None
    assert split_carry(replace(leg, name='place_release')) is None
    for key in ('velocities', 'accelerations'):
        moving = replace(knots[1], **{key: (.005,)*6})
        assert split_carry(replace(leg, knots=(knots[0], moving, knots[-1]))) is None


@pytest.mark.parametrize('case', [
    'late_success', 'late_budget', 'timely', 'missing', 'identity', 'bad_samples', 'bad_budget', 'admit_late',
])
def test_rejected_split_requires_a_matching_late_reply(tmp_path, stationary_carry, case):
    from dataclasses import asdict
    from hashlib import sha256

    from luggage_msgs.msg import RouteLegResultV2
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_planning.joint_operation.certification import _wire_leg
    from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
    from rclpy.serialization import serialize_message

    from g10_planes.integration.support.audit_held import check_split
    from g10_planes.integration.support.rest_check import split_carry

    velocity, acceleration = cartesian_joint_limits(.2, .1)
    identity = dict(request_id='check', route_digest='route', scene_digest='scene')
    first, second = [ValidateRouteV2.Request(**identity, legs=[_wire_leg(part)],
                     joint_velocity_limits=[velocity]*6, joint_acceleration_limits=[acceleration]*6)
                     for part in split_carry(stationary_carry)]
    count = second.legs[0].n_samples
    budget = case in ('late_budget', 'bad_budget')
    verdict = RouteLegResultV2(edge_id='carry', valid=not budget,
        reason='BUDGET_EXCEEDED' if budget else '', n_samples=count,
        first_invalid_sample=0 if budget else count, min_distance_m=[.1]*count)
    reply = ValidateRouteV2.Response(**identity, model_sha256='model', result=3 if budget else 0,
                                     all_valid=not budget, leg_results=[verdict])
    if case == 'identity':
        reply.scene_digest = 'other'
    if case == 'bad_samples':
        verdict.n_samples -= 1
    if case == 'bad_budget':
        verdict.valid = True

    root = tmp_path/'rest'
    root.mkdir()
    (tmp_path/'manifest.json').write_text(json.dumps(dict(model_sha256='model')))
    records = []
    kind = 'view_certification_response' if case == 'timely' else 'view_certification_late_response'
    for name, message in [('view_certification_request', second), (kind, reply)]:
        data = serialize_message(message)
        (root/name).write_bytes(data)
        records.append(dict(kind=name, file=name, sha256=sha256(data).hexdigest()))
    if case == 'missing':
        records.pop()
    (root/'manifest.json').write_text(json.dumps(dict(exit=0, records=records)))
    saved = json.loads(json.dumps(asdict(stationary_carry)))
    if case in ('late_success', 'late_budget'):
        check_split(tmp_path, first, saved, late=True)
    else:
        with pytest.raises(AssertionError):
            check_split(tmp_path, first, saved, late=case != 'admit_late')


@pytest.mark.parametrize('change', ['joints', 'motion', 'release', 'certificate'])
def test_rejected_carry_must_stay_at_hold(tmp_path, change):
    from g10_planes.integration.support.audit_held import check_carry_rejection
    from g10_planes.integration.support.held_scene import Q_HOLD

    reason = 'revalidate_carry_rejected'
    row = dict(complete=False, state='holding', reason=reason, release_count=0, retained_count=0)
    events = [dict(event='revalidate', leg='carry', actual_q=list(Q_HOLD), accepted=False),
              dict(event='terminal', stage='revalidate_carry', state='holding', reason=reason)]
    feedback = dict(events=events, accepted=False, state='holding', reason=reason, actual_q=list(Q_HOLD),
                    release_ns=None, confirmation_count=0, virtual_ns=0, may_have_payload=True)
    checks = [dict(accepted=True, certificate_id='first'),
              dict(accepted=False, certificate_id='', reason='OPERATION_CANCELLED_OR_DEADLINE')]
    trace = [dict(leg='carry', actual=list(Q_HOLD), checks=checks)]
    path = tmp_path/'revalidation.json'
    path.write_text(json.dumps(trace))
    check_carry_rejection(tmp_path, row, feedback, 'first')

    if change == 'joints':
        feedback['actual_q'][0] += .1
    elif change == 'motion':
        events.insert(1, dict(event='feedback', leg='carry'))
    elif change == 'release':
        feedback['release_ns'] = 123
    else:
        checks[1]['certificate_id'] = 'late'
        path.write_text(json.dumps(trace))
    with pytest.raises(AssertionError):
        check_carry_rejection(tmp_path, row, feedback, 'first')
