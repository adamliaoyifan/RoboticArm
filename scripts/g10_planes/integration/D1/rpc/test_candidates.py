"""Synthetic F06F input, real observer, pickup, study and certification services."""
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
from threading import Event
from time import monotonic, monotonic_ns

import pytest
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation

from luggage_msgs.msg import JointOperationPlanV2
from luggage_msgs.srv import ConfirmStudyFace, SelectStudyFace
from luggage_perception.frozen_suction_service import binding_to_message
from luggage_perception.ros_suction_domain import domain_from_message
from luggage_planning.deploy.study_evidence import prepare_request
from luggage_planning.joint_operation.study_target import lookup

from replay_choice import replay
from plus_directed import DirectedCapture
from test_plus import check, native_stack, observer_owner, pickup_detector, prepare_stack, render, run_pair


STAGES = ['align', 'pick_contact', 'pick_lift', 'carry', 'place_release', 'place_retreat']
VERIFIED = 'STUDY_CANDIDATE_VERIFIED'


def record(directory, **row):
    with (directory / 'cases.jsonl').open('a') as stream:
        print(json.dumps(row, allow_nan=False), file=stream)
    print(row['request_id'], row['diagnostic'], flush=True)


def submit(adapter, session, wire, label, *, lookup_ns=None):
    case = adapter.directory / label
    case.mkdir()
    (case / 'request.cdr').write_bytes(serialize_message(wire))
    completed = Event()
    started = monotonic_ns()
    future = adapter.client.call_async(wire)
    future.add_done_callback(lambda _: completed.set())
    assert completed.wait(36.) and future.done(), f'{label} RPC timeout'
    elapsed = monotonic_ns() - started
    response = future.result()
    (case / 'response.cdr').write_bytes(serialize_message(response))
    result = response.result
    output = session / 'requests' / sha256(wire.request_id.encode()).hexdigest()
    report = {}
    if result.visualization_ref:
        assert session.parent / result.visualization_ref == output / 'summary.json'
        report = json.loads((output / 'summary.json').read_bytes())
    record(adapter.directory.parent, label=label, request_id=wire.request_id,
           session_id=wire.session_id, version=wire.version, catalog_id=wire.catalog_id,
           placement_id=wire.placement_id, diagnostic=result.diagnostic, rpc_ns=elapsed,
           confirmed_ns=wire.confirmed_stamp_ns, capture_ns=wire.robot_state_stamp_ns,
           observation=wire.suction.observation_id, domain=wire.suction.domain_sha256,
           lookup_ns=lookup_ns, solver_ns=report.get('solver_ns'),
           recheck_ns=report.get('validation', {}).get('recheck_ns'),
           pose=report.get('pose_id'), heading=report.get('heading'),
           settled_quaternion_xyzw=report.get('settled_quaternion_xyzw'),
           summary=result.visualization_ref)
    assert not result.segments
    if report:
        for field in ('session_id', 'version', 'catalog_id', 'placement_id', 'request_id'):
            assert report[field] == getattr(wire, field)
        assert report['diagnostic'] == result.diagnostic
        assert report['solver_ns'] <= 30_000_000_000
        if result.diagnostic != VERIFIED:
            assert not report['path'] and not (output / 'path.json').exists()
    return result.diagnostic, output, report


def negative_controls(adapter, session, wire, capture):
    reason, _, report = submit(adapter, session, wire, 'duplicate')
    assert reason == 'STUDY_REQUEST_CLOSED' and not report

    # Give each mutation a valid retention of the same sensor input under its own request ID.
    stale = 'STUDY_CANDIDATE_STALE'
    controls = (
        ('unknown', 'placement_id', '0' * 64, 'UNKNOWN_PLACEMENT'),
        ('wrong-catalog', 'catalog_id', '0' * 64, 'STUDY_CATALOG_EXPIRED'),
        ('old-map', 'evidence.restored_revision', wire.evidence.restored_revision - 1, stale),
        ('wrong-box', 'evidence.instance_id', 'other-box', stale),
        ('wrong-face', 'selected.mask_sha256', '0' * 64, stale),
        ('old-confirmation', 'confirmed_stamp_ns', capture['stamp_ns'], stale),
        ('old-observation', 'suction.observation_id', capture['observation_id'], stale),
        ('old-domain', 'suction.domain_sha256', capture['domain_sha256'], stale),
        ('wrong-policy', 'suction.quality_policy_sha256', '0' * 64, stale),
    )
    if os.environ.get('D1_REFERENCE_CASES'):
        controls += (('reused', None, None, stale),)
    for label, field, replacement, expected in controls:
        changed = deepcopy(wire)
        changed.request_id += '-' + label
        retained = adapter.f.root.observed_contacts.retain(
            domain_from_message(changed.domain), changed.detection, request_id=changed.request_id,
            observation_id=changed.suction.observation_id, deadline=monotonic() + 5.,
            cancelled=lambda: False)
        assert retained.retained, retained.reason
        changed.suction = binding_to_message(retained.observation.binding)
        if field:
            parent, _, name = field.rpartition('.')
            target = getattr(changed, parent) if parent else changed
            assert getattr(target, name) != replacement
            setattr(target, name, replacement)
        reason, output, report = submit(adapter, session, changed, label)
        assert reason == expected and report
        if os.environ.get('D1_REFERENCE_CASES') and label != 'reused':
            assert report['refusal_stage'] == 'catalog_lookup'
            assert report['refusal_reason'] == reason
        assert not (output / 'attempts.jsonl').exists()


def verify_selection(adapter, session, wire, item, *, recommended):
    cold_start = monotonic_ns()
    first = lookup(session, wire)
    cold_ns = monotonic_ns() - cold_start
    started = monotonic_ns()
    row = lookup(session, wire)
    elapsed = monotonic_ns() - started
    reason, output, report = submit(adapter, session, wire, item['pose_id'], lookup_ns=elapsed)
    assert first == row
    (adapter.directory / item['pose_id'] / 'lookup.json').write_text(
        json.dumps(dict(first_ns=cold_ns, hot_ns=elapsed, in_budget=elapsed <= 250_000_000)))
    assert row['display'] == item and row == json.loads((output / 'target.json').read_bytes())
    assert (report['pose_id'], report['heading']) == (item['pose_id'], item['heading'])
    attempt, = map(json.loads, (output / 'attempts.jsonl').read_text().splitlines())
    target = attempt['target']
    window = target['proposal']['window']
    assert target['heading'] == item['heading']
    assert window['center'] == pytest.approx(row['pose']['translation'], abs=1e-6, rel=0)
    assert window['depth_up'] == (item['pose_id'] in ('WHD', 'HWD'))
    expected = Rotation.from_euler('z', item['heading'], degrees=True)
    if window['depth_up']:
        expected *= Rotation.from_euler('x', 90, degrees=True)
    actual = Rotation.from_quat(row['pose']['quaternion_xyzw'])
    assert (expected.inv() * actual).magnitude() <= 1e-6
    if reason != VERIFIED:
        assert not recommended and reason == attempt['reason']
        assert reason.startswith(('STUDY_PREFILTER:', 'STUDY_ADMISSION:', 'CONTACT_PROPOSAL:',
                                  'DIRECTED_QUALITY:', 'LOCAL_EVIDENCE_REFUSED:',
                                  'WHOLE_CHAIN_CERTIFICATION_REFUSED:', 'STUDY_PICK', 'STUDY_PLACE',
                                  'ALIGN_CONNECTION_MISS', 'CARRY_CONNECTION_MISS')), reason
        return

    if os.environ.get('D1_REFERENCE_CASES'):
        q = wire.evidence.world_from_container.rotation
        world = Rotation.from_quat([q.x, q.y, q.z, q.w]) * expected
        settled = Rotation.from_quat(report['settled_quaternion_xyzw'])
        assert (world.inv() * settled).magnitude() <= 1e-6
    assert report['validation']['recheck_ns'] <= 2_000_000_000
    for label in ('compressed', 'exact'):
        assert report['validation'][label]['certificate_id']
    assert report['path'] == json.loads((output / 'path.json').read_bytes())
    assert [leg['name'] for leg in report['path']] == STAGES
    assert all(len(leg['points']) >= 2 for leg in report['path'])
    plan = JointOperationPlanV2(request_id=wire.request_id, plan_digest=report['plan_digest'])
    receipt = check(adapter.f, plan)
    assert not receipt.current and receipt.reason == 'PLAN_NOT_CURRENTLY_ISSUED'


def compare_cases(path):
    rows = list(map(json.loads, Path(path).read_text().splitlines()))
    return [(r['label'], r['pose'], r.get('window_key', r['heading']), r['diagnostic'])
            for r in rows if r['label'] != 'reused']


@pytest.mark.parametrize('prepare_stack', ['pickup_detector_observer'], indirect=True)
@pytest.mark.parametrize('observer_owner', [render], indirect=True)
def test_directed_candidate_rpc(prepare_stack, observer_owner, pickup_detector):
    fixture = prepare_stack
    seen = set()
    revisions = []

    def interact(session, snapshot, surface, initial, fresh, directory, x, y):
        original = session.read()
        selected = session.select(SelectStudyFace.Request(
            session_id=original.session_id, version=original.version, x=x, y=y))
        assert selected.diagnostic == 'SELECTED'
        view = selected.view
        request_id = directory.name + '-confirmed'
        reply = session.confirm(ConfirmStudyFace.Request(
            session_id=view.session_id, version=view.version, request_id=request_id,
            confirmation_id=selected.confirmation_id))
        (directory / 'reply.cdr').write_bytes(serialize_message(reply))
        assert reply.diagnostic == 'COMPLETED' and reply.result.diagnostic == 'STUDY_VERIFIED'
        assert [leg.stage for leg in reply.result.segments] == STAGES
        folder = (fixture.directory / 'study' / reply.result.visualization_ref).parent
        auto = json.loads((folder / 'summary.json').read_bytes())
        catalog = json.loads((folder / 'catalog.json').read_bytes())
        capture = json.loads((folder / 'targets.json').read_bytes())['capture']
        decision = replay(folder, os.environ['D1_T_ROOT'], auto)
        with pytest.raises(AssertionError):
            replay(folder, os.environ['D1_T_ROOT'], dict(auto, heading=(auto['heading']+180) % 360))
        (directory/'decision.json').write_text(json.dumps(decision))
        revisions.append(snapshot.source.map_revision)
        record(fixture.directory, label='automatic', request_id=request_id,
               session_id=view.session_id, version=view.version, catalog_id=catalog['catalog_id'],
               placement_id=catalog['recommended_id'], diagnostic=reply.result.diagnostic,
               solver_ns=auto['solver_ns'], catalog_ns=auto['catalog_ns'],
               manual_catalog_ns=auto['manual_catalog_ns'], total_ns=auto['elapsed_ns'],
               recheck_ns=auto['validation']['recheck_ns'], directions=auto['directions'],
               window_key=auto['window_key'], attempted_targets=decision['workload'],
               items=len(catalog['items']), pose=auto['pose_id'], heading=auto['heading'],
               observation=capture['observation_id'], domain=capture['domain_sha256'],
               capture_ns=capture['stamp_ns'], revision=snapshot.source.map_revision)
        if os.environ.get('D1_REFERENCE_CASES'):
            assert auto['catalog_ready_ns'] - auto['enumeration_started_ns'] == auto['catalog_ns']
        assert auto['catalog_ns'] <= 10_000_000_000 and auto['solver_ns'] <= 30_000_000_000
        assert auto['validation']['recheck_ns'] <= 2_000_000_000
        assert auto['pose_id'] in ('WDH', 'DWH') and auto['comparison_complete']
        attempts = (folder / 'attempts.jsonl').read_text().splitlines()
        assert not any(json.loads(line)['target']['proposal']['window']['depth_up'] for line in attempts)
        assert fresh[0].domain.domain_sha256 == capture['domain_sha256']
        assert fresh[0].suction.observation_id == capture['observation_id']

        # The observer snapshot stays valid for two extra 500 ms sensor histories.
        # Start with a known reachable winner, then cover each remaining footprint once.
        winner, = (d for d in catalog['items'] if d['id'] == catalog['recommended_id'])
        upright = winner
        if winner['pose_id'] in seen:
            upright = next(d for d in catalog['items'] if d['pose_id'] in {'WDH', 'DWH'} - seen)
        side_pose = 'WHD' if len(revisions) == 1 else 'HWD'
        side = next(d for d in catalog['items'] if d['pose_id'] == side_pose)
        with DirectedCapture(fixture, pickup_detector, directory, initial) as adapter:
            for item in (upright, side):
                request_id = directory.name + '-' + item['pose_id']
                confirmed = adapter.stamp + 1
                sample = adapter.capture(request_id, confirmed, monotonic_ns())
                assert capture['stamp_ns'] < confirmed < sample.robot_state_stamp_ns
                assert sample.suction.observation_id != capture['observation_id']
                assert sample.domain.domain_sha256 != capture['domain_sha256']
                wire = prepare_request(view, request_id, confirmed, sample,
                                       catalog_id=catalog['catalog_id'], placement_id=item['id'])
                verify_selection(adapter, folder, wire, item, recommended=item == winner)
                if not seen:
                    negative_controls(adapter, folder, wire, capture)
                seen.add(item['pose_id'])
        assert json.loads((folder / 'summary.json').read_bytes()) == auto
        assert json.loads((folder / 'catalog.json').read_bytes()) == catalog
        return reply.result

    run_pair(fixture, pickup_detector, interact=interact)
    assert len(revisions) == 2 and revisions[0] < revisions[1]
    assert seen == {'WDH', 'DWH', 'WHD', 'HWD'}
    reference = os.environ.get('D1_REFERENCE_CASES')
    if reference:
        assert compare_cases(fixture.directory / 'cases.jsonl') == compare_cases(reference)
    rows = list(map(json.loads, (fixture.directory / 'cases.jsonl').read_text().splitlines()))
    checks = [row['lookup_ns'] for row in rows if row.get('lookup_ns') is not None]
    assert len(checks) == 4
    print('lookup_ns', checks, 'within_limit', max(checks) <= 250_000_000)
    if os.environ.get('D1_MEASURE_BASELINE') != '1':
        assert max(checks) <= 250_000_000, checks
