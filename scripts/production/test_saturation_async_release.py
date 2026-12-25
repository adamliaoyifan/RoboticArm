"""The driver records release completions while synchronous calls are in flight."""
from pathlib import Path

import pytest
from moveit_msgs.action import ExecuteTrajectory
from uld_occ_observer.srv import GetSnapshot, ReleaseSnapshot

from chain_controller import check_observation_dispatches
from newton_clock import _check_saturation_pickup
from test_newton_clock import record
from test_saturation_controller import result
from test_saturation_pickup import pickup_run


def capture(world, completion, fault=''):
    facts, truth = pickup_run(world, count=1)
    driver = world/'operation/driver'
    lease = GetSnapshot.Response(handle='1:54', status='OK')
    lease.identity.epoch = 1
    release = ReleaseSnapshot.Request(handle='foreign' if fault == 'foreign' else lease.handle)
    ack = ReleaseSnapshot.Response(status='ERROR' if fault == 'failed' else 'OK')
    events = [
        (4.2, 'observer_get_snapshot_request', GetSnapshot.Request(expected_epoch=1)),
        (4.3, 'observer_get_snapshot_response', lease),
        (4.5, 'observer_release_request', release),
        (4.6, 'failure_map_receipt', b'{}'),
        (completion, 'observer_release_response', ack),
    ]
    if fault == 'duplicate':
        events.append((5.6, 'observer_release_response', ack))
    if fault == 'missing_request':
        del events[2]
    if fault == 'missing_reply':
        events.pop()
    if fault == 'unrelated':
        events.append((5.2, 'failure_map_receipt', b'{}'))
    if fault == 'unrelated_only':
        events[-1] = (completion, 'failure_map_receipt', b'{}')
    if completion > 5.6:
        events.extend([(5.7, 'observe_pick_dispatch_goal', ExecuteTrajectory.Goal()),
                       (5.85, 'observe_pick_dispatch_result', result())])
        stage, = (row for row in facts['stages'] if row['stage'].endswith('return_pick_ready'))
        stage['elapsed_s'] = .3
    original = facts['records']
    additions = [dict(wall_monotonic=t, name=name, message=msg) for t, name, msg in events]
    rows = sorted(original + additions, key=lambda r: r['wall_monotonic'])
    files = {}
    for i, row in enumerate(rows):
        if 'file' in row:
            old = Path(row['file'])
            new = str(old.with_name(f'{i:04d}_' + old.name.partition('_')[2]))
            files[row['file']] = new
            (driver/old).rename(driver/new)
            row['file'] = new
        else:
            name, message = row.pop('name'), row.pop('message')
            schema = type(message)
            row.update(record(driver, f'{i:04d}_{name}.cdr', message),
                       ros_type=schema.__module__ + '.' + schema.__name__)
            if name == 'observer_release_response':
                if fault == 'stamp':
                    row['wall_monotonic'] = 5.51
                if fault == 'type':
                    row['ros_type'] = 'raw_bytes'
                if fault == 'hash':
                    row['sha256'] = '0'*64
    facts['records'] = rows
    for cycle in facts['cycles']:
        for key in ('prepare_records', 'execute_records'):
            if key in cycle:
                cycle[key] = [files[path] for path in cycle[key]]
    return facts, truth


@pytest.mark.parametrize('completion', [4.55, 4.7, 5.3, 5.55])
def test_release_callback_can_overlap_finalize(tmp_path, completion):
    facts, truth = capture(tmp_path, completion)
    _check_saturation_pickup(tmp_path, facts, truth)


@pytest.mark.parametrize('fault', [
    'foreign', 'failed', 'missing_request', 'missing_reply', 'unrelated', 'unrelated_only',
    'duplicate', 'stamp', 'type', 'hash',
])
def test_only_a_verified_pending_release_can_interrupt_finalize(tmp_path, fault):
    facts, truth = capture(tmp_path, 5.3, fault)
    with pytest.raises(ValueError, match='PICKUP_V2_SEQUENCE|DRIVER_RELEASE|CAPTURE_DIGEST'):
        _check_saturation_pickup(tmp_path, facts, truth)


def test_release_reply_cannot_precede_its_request(tmp_path):
    facts, truth = capture(tmp_path, 4.4)
    with pytest.raises(ValueError, match='DRIVER_RELEASE'):
        _check_saturation_pickup(tmp_path, facts, truth)


def test_return_view_acquires_its_own_snapshot_before_motion(tmp_path):
    facts, _ = capture(tmp_path, 5.8)
    with pytest.raises(ValueError, match='OBSERVATION_TERMINAL'):
        check_observation_dispatches(tmp_path/'operation/driver', facts, 'pick')


def test_overlapping_release_does_not_replace_physics_evidence(tmp_path):
    facts, truth = capture(tmp_path, 5.3)
    reply, = (row for row in facts['records'] if row['file'].endswith('_physics_finalize_response.cdr'))
    reply['sha256'] = '0'*64
    with pytest.raises(ValueError, match='CAPTURE_DIGEST'):
        _check_saturation_pickup(tmp_path, facts, truth)
