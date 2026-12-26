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


def test_split_only_at_stationary_middle_and_keep_original():
    from dataclasses import replace
    from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
    from g10_planes.integration.support.rest_check import split_carry
    knots = tuple(JointKnot((q,)*6, (0.,)*6, (0.,)*6, (), stamp)
                  for q, stamp in ((0., 0), (.01, 213456789), (.02, 411111111)))
    leg = OperationLeg('carry', 'carry', 'check', 'world', 1, OPERATION_JOINTS, knots)
    first, last = split_carry(leg)
    assert first.knots[-1].positions == last.knots[0].positions == knots[1].positions
    assert last.knots[0].time_from_start_ns == 0
    assert last.knots[1].time_from_start_ns + first.knots[1].time_from_start_ns == 411111111
    assert split_carry(first) is None
    assert split_carry(replace(leg, name='place_release')) is None
    for key in ('velocities', 'accelerations'):
        moving = replace(knots[1], **{key: (.005,)*6})
        assert split_carry(replace(leg, knots=(knots[0], moving, knots[-1]))) is None
