import json
import numpy as np
import pytest

from chain_execution import audit_states, check_scans
from chain_timing import completed_prefix


def test_scan_mode_is_measured_and_not_just_a_requested_setting(tmp_path):
    file = tmp_path/'lidar_frames.jsonl'
    profile = dict(ray_timing='per_ray', geometry_precision='double')
    row = dict(profile, kind='frame', frame_seq=0, epoch=1, t0_ns=0, stamp_min_ns=2,
               stamp_max_ns=9, header_ns=10, motion=dict(gap_ns=0, casts_clamped=0),
               n_dense=10, n_hits=5, n_inf=5, wire_sha256='a'*64)
    file.write_text(json.dumps(row))
    assert check_scans(tmp_path, profile, 1)['frames'] == 1
    with pytest.raises(ValueError, match='PROFILE'):
        check_scans(tmp_path, {}, 1)
    for delta in (dict(geometry_precision='single'), dict(ray_timing='midpoint'),
                  dict(stamp_min_ns=9), dict(frame_seq=2), dict(epoch=0)):
        file.write_text(json.dumps(dict(row, **delta)))
        with pytest.raises(ValueError, match='LIDAR'):
            check_scans(tmp_path, profile, 1)


def test_empty_scan_during_return_requires_complete_ray_accounting(tmp_path):
    profile = dict(ray_timing='per_ray', geometry_precision='double')
    first = dict(profile, kind='frame', frame_seq=0, epoch=1, t0_ns=0, header_ns=10,
                 motion=dict(gap_ns=0, casts_clamped=0), wire_sha256='a'*64,
                 n_dense=92160, n_hits=0, n_inf=92160, stamp_min_ns=None, stamp_max_ns=None)
    last = dict(first, frame_seq=1, t0_ns=10, header_ns=20, n_hits=1, n_inf=92159,
                stamp_min_ns=14, stamp_max_ns=14)

    def check(*frames):
        (tmp_path/'lidar_frames.jsonl').write_text('\n'.join(map(json.dumps, frames)))
        return check_scans(tmp_path, profile, 1)

    result = check(first, last)
    assert (result['frames'], result['empty_frames'], result['frames_with_returns']) == (2, 1, 1)
    with pytest.raises(ValueError, match='LIDAR_NO_RETURNS'):
        check(first)
    for broken in (dict(stamp_min_ns=1), dict(n_inf=0), dict(n_dense=0, n_inf=0),
                   dict(motion=dict(gap_ns=1, casts_clamped=0)), dict(wire_sha256='')):
        with pytest.raises(ValueError, match='LIDAR'):
            check(dict(first, **broken), last)
    for broken in (dict(stamp_max_ns=None), dict(stamp_min_ns=None), dict(t0_ns=11)):
        with pytest.raises(ValueError, match='LIDAR'):
            check(first, dict(last, **broken))


def sequence():
    rows, events = [], []
    for i in range(2):
        generation = 1+2*i
        arrival = dict(model_name=f'carryon_1_{generation}', generation=generation)
        for j in range(204):
            seq = len(rows)+1
            pose = [0., 0., .1, 0., 0., 0., 1.]
            held = j == 1
            row = dict(seq=seq, sim_ns=seq*10**7, epoch=1, arrival=arrival,
                       phase=('PICKUP' if not j else 'HELD' if held else 'RELEASED'),
                       mask='held' if held else 'empty', pose=pose, twist=[0.]*6,
                       contacts=int(not held), floor_contacts=[1]*i+[int(j>1)]+[0]*(1-i),
                       base_fk=dict(suction_contact_frame=np.eye(4).tolist()),
                       tcp_velocity=[0.]*6, payload_clearance=dict(gap_m=.015),
                       placed_clearance=dict(gap_m=.011),
                       bodies=[pose+[0.]*6 for _ in range(2)])
            rows.append(row)
            if j < 2:
                state = dict(pose=pose, twist=[0.]*6, held=held)
                switch = dict(operation='release' if held else 'attach', epoch=1, arrival=arrival,
                              seq=seq, sim_ns=row['sim_ns'], prior=state, before=state,
                              after=dict(state, held=not held))
                events.append(dict(seq=seq, switch=switch, gate='ok'))
    return rows, events


def audit(rows, events):
    geometry = np.array([[0., 0., -.1]]), np.array([[-1., -1., 0.], [1., 1., 0.]])
    return audit_states(rows, events, geometry, 1, 10**7, 2, len(rows), np.eye(4))


def test_two_complete_windows_use_active_body_only():
    rows, events = sequence()
    first, second = audit(rows, events)
    assert first['minimum_held_clearance_m'] == .015
    assert second['minimum_held_clearance_m'] == .011
    assert first['settlement']['horizontal_drift_m'] == 0


@pytest.mark.parametrize('fault', ['support','held','floor','drift','velocity','pose','stamp',
                                   'generation','release','short','gap','twist','missing'])
def test_bad_sequence_cannot_hide_behind_a_good_final_frame(fault):
    rows, events = sequence()
    if fault == 'support':
        rows[204]['contacts'] = 0
    if fault == 'held':
        rows[205]['contacts'] = 1
    if fault == 'floor':
        rows[-5]['floor_contacts'][1] = 0
    if fault == 'drift':
        rows[209]['bodies'][0][0] = .011
    if fault == 'velocity':
        rows[99]['bodies'][0][8] = .03
    if fault == 'pose':
        events[-1]['switch']['after']['pose'] = rows[0]['pose'][:]
        events[-1]['switch']['after']['pose'][0] = .02
    if fault == 'stamp':
        events[0]['switch']['sim_ns'] += 1
    if fault == 'generation':
        rows[206]['arrival'] = rows[1]['arrival']
    if fault == 'release':
        events.pop()
    if fault == 'short':
        rows = rows[:-2]
    if fault == 'gap':
        rows[205]['placed_clearance']['gap_m'] = 0.
    if fault == 'twist':
        events[3]['switch']['after']['twist'] = [1.]*6
    if fault == 'missing':
        del rows[244]
    with pytest.raises(ValueError):
        audit(rows, events)


def test_failed_second_cycle_keeps_only_the_unqualified_prefix(tmp_path):
    path = tmp_path/'operation/driver'
    path.mkdir(parents=True)
    cycle = dict(status='complete', index=1, placed=True, begin=1., end=4., plan_digest='a')
    done = dict(success=True, index=1, plan_digest='a')
    (path/'manifest.json').write_text(json.dumps(dict(
        cycles=[cycle, dict(status='failed')], completed_boxes=[done])))
    result = completed_prefix(tmp_path, dict(boxes=[], verdict='FAIL'))
    assert result == dict(verdict='FAIL', boxes=[dict(index=1, cycle_wall_s=3., qualified=False, plan='a')])
