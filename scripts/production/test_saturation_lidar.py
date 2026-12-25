"""LiDAR receipts in uncapped worlds, including partial final acquisitions."""
from hashlib import sha256
import json
from types import SimpleNamespace

import numpy as np
import pytest

from accept_simulation import check_stream, read
from chain_execution import check_scans
from luggage_newton.lidar import FIELDS, Lidar, PERIOD_NS, POINT_STEP


PROFILE = dict(ray_timing='per_ray', geometry_precision='double')


def stationary_lidar(world, manifest, steps, q):
    """Small receipts for the observer tests' fixed six-joint trajectory."""
    manifest.update(PROFILE)
    hello = dict(read(world/'hello.json'), seq=0, sim_ns=0)
    (world/'hello.json').write_text(json.dumps(hello))
    ticks = PERIOD_NS // hello['dt_ns']
    frames = steps // ticks - 1
    dense = 720 * 128
    layout = dict(point_step=POINT_STEP, fields=[
        dict(name=k, offset=o, datatype=t) for k, o, t in FIELDS])
    summary = dict(states=steps, frames=frames, casts=steps-ticks, period_ns=PERIOD_NS,
                   sampler_frame_index=frames, dense_shape=[dense, 3], layout=layout,
                   raw_bytes=frames*dense*POINT_STEP, lidar_bytes=frames*(dense//5)*POINT_STEP,
                   rejected=0, skipped_stale=0, epoch_resets=0, missed_frames=0, casts_clamped=0)
    (world/'lidar_summary.json').write_text(json.dumps(summary))
    motion = dict(states=ticks, gap_ns=0, casts_clamped=0, q_start=q, q_end=q,
                  moved=False, max_step_delta_q=0., max_abs_dq=0.)
    with (world/'lidar_frames.jsonl').open('w') as stream:
        for i in range(frames):
            start = (i+1)*PERIOD_NS
            row = dict(PROFILE, kind='frame', epoch=hello['epoch'], frame_seq=i, t0_ns=start,
                       header_ns=start+PERIOD_NS, stamp_min_ns=start+543, stamp_max_ns=start+543,
                       n_dense=dense, n_hits=1, n_inf=dense-1, stratum_width=dense//5,
                       sampler_frame_index=i+1, motion=motion,
                       wire_sha256=sha256(str(i).encode()).hexdigest())
            stream.write(json.dumps(row)+'\n')


def record(world, dt, steps):
    """Exercise the publisher without a ROS graph. Return one, zero, then all rays."""
    node = SimpleNamespace(create_publisher=lambda *a: SimpleNamespace(publish=lambda msg: None),
                           destroy_publisher=lambda pub: None)

    def scan(pair, rays, fractions):
        frame = pair[0]['sim_ns'] // PERIOD_NS
        points = np.full_like(rays, np.inf)
        if pair[0]['sim_ns'] == PERIOD_NS:
            points[0] = rays[0]
        return rays if frame >= 3 else points

    publisher = Lidar(node, SimpleNamespace(precision=True, scan_motion=scan), world, ray_timing='per_ray')
    rows = []
    for i in range(1, steps+1):
        row = dict(seq=i, sim_ns=i*dt, dt_ns=dt, epoch=42, q=[i/1000.] * 6, dq=[-i/50.] * 6,
                   pose=[0.]*6+[1.], twist=[0.]*6)
        rows.append(row)
        publisher.step(row)
    publisher.close()
    (world/'hello.json').write_text(json.dumps(dict(epoch=42, dt_ns=dt, seq=0, sim_ns=0)))
    manifest = dict(PROFILE, until_saturation=True, dt_ms=dt//10**6, steps=steps)
    return manifest, rows


def audit(world, manifest, rows):
    from chain_execution import SaturationScans

    scans = SaturationScans(world, read(world/'hello.json'))
    for row in rows:
        scans.step(row)
    return check_stream(world, 'lidar', manifest, scans=scans)


@pytest.mark.parametrize('observed', [0, 1, 39])
def test_physical_scan_audit_requires_all_steps(tmp_path, observed):
    manifest, rows = record(tmp_path, 10_000_000, 40)
    with pytest.raises(ValueError, match='LIDAR_STEP_COUNT'):
        audit(tmp_path, manifest, rows[:observed])


@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
@pytest.mark.parametrize('periods,tail', [(2, 0), (3, 0), (4, -1), (4, 0), (4, 1)])
def test_real_publisher_boundaries(tmp_path, dt, periods, tail):
    steps = periods * (PERIOD_NS // dt) + tail
    manifest, rows = record(tmp_path, dt, steps)
    expected = periods - 1 - (tail < 0)
    assert check_stream(tmp_path, 'lidar', manifest)['frames'] == expected
    result = check_scans(tmp_path, manifest, 42)
    assert result['frames'] == expected and result['empty_frames'] == int(expected >= 2)
    assert audit(tmp_path, manifest, rows)['frames'] == expected


@pytest.mark.parametrize('loss', ['declared', 'hidden', 'first', 'interior', 'extra', 'too_short'])
@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
def test_only_complete_physical_intervals_can_be_reported(tmp_path, dt, loss):
    manifest, rows = record(tmp_path, dt, 4 * (PERIOD_NS // dt) + int(loss != 'hidden'))
    path, counts = tmp_path/'lidar_frames.jsonl', tmp_path/'lidar_summary.json'
    frames = list(map(json.loads, path.read_text().splitlines()))
    summary = read(counts)
    if loss == 'extra':
        frames.append(dict(frames[-1], frame_seq=3, t0_ns=4*PERIOD_NS, header_ns=5*PERIOD_NS))
    elif loss == 'too_short':
        frames.clear()
    else:
        frames.pop({'first': 0, 'interior': 1}.get(loss, -1))
        summary['missed_frames'] = int(loss == 'declared')
    for key in ('raw_bytes', 'lidar_bytes', 'sampler_frame_index', 'frames'):
        summary[key] = summary[key] * len(frames) // 3
    path.write_text(''.join(json.dumps(f)+'\n' for f in frames))
    counts.write_text(json.dumps(summary))
    for fn, args in [(check_stream, ('lidar', manifest)), (check_scans, (manifest, 42)),
                     (audit, (manifest, rows))]:
        with pytest.raises(ValueError, match='LIDAR'):
            fn(tmp_path, *args)


@pytest.mark.parametrize('field', [
    'rejected', 'skipped_stale', 'epoch_resets', 'missed_frames', 'casts_clamped',
    'raw_bytes', 'lidar_bytes', 'sampler_frame_index', 'states', 'casts', 'frames',
    'period_ns', 'dense_shape', 'layout', 'missing', 'boolean'])
def test_summary_cannot_hide_loss(tmp_path, field):
    manifest, _ = record(tmp_path, 10_000_000, 49)
    path = tmp_path/'lidar_summary.json'
    summary = read(path)
    if field == 'missing':
        del summary['rejected']
    elif field == 'boolean':
        summary['missed_frames'] = False
    elif field == 'dense_shape':
        summary[field][0] -= 1
    elif field == 'layout':
        summary[field]['fields'][-1]['offset'] -= 1
    else:
        summary[field] += 1
    path.write_text(json.dumps(summary))
    with pytest.raises(ValueError, match='LIDAR'):
        check_stream(tmp_path, 'lidar', manifest)


@pytest.mark.parametrize('field,value', [
    ('epoch', 41), ('frame_seq', True), ('sampler_frame_index', 0), ('stratum_width', 0),
    ('n_inf', 1), ('n_dense', 2), ('wire_sha256', 'x'*64), ('wire_sha256', 'stale'),
    ('ray_timing', 'midpoint'), ('geometry_precision', 'single'), ('shift', 1), ('seam', 1),
    ('stamp_min_ns', 300000000.), ('stamp_max_ns', 400000000.), ('stamp_min_ns', 300000544.),
    ('stamp_max_ns', 399998372.), ('stamp_max_ns', float('inf')), ('empty', 0),
    ('motion', None), ('motion.states', 9), ('motion.gap_ns', 1), ('motion.casts_clamped', 1),
    ('motion.q_start', [1.]*6), ('motion.moved', False), ('motion.max_abs_dq', float('nan')),
    ('event', 'frame_gap'), ('event', 'frames_skipped'), ('event', 'epoch_reset')])
def test_scan_transition_and_exact_ray_schedule(tmp_path, field, value):
    manifest, _ = record(tmp_path, 10_000_000, 40)
    path = tmp_path/'lidar_frames.jsonl'
    frames = list(map(json.loads, path.read_text().splitlines()))
    if field == 'event':
        frames.append(dict(kind=value))
    elif field == 'seam':
        frames[0]['header_ns'] += value
        frames[1]['t0_ns'] += value
    elif field == 'shift':
        for frame in frames:
            for stamp in ('t0_ns', 'header_ns', 'stamp_min_ns', 'stamp_max_ns'):
                if frame[stamp] is not None:
                    frame[stamp] -= value
    elif field == 'empty':
        frames[1]['stamp_min_ns'] = value
    elif field.startswith('motion.'):
        frames[-1]['motion'][field.split('.')[1]] = value
    elif value == 'stale':
        frames[-1][field] = frames[-2][field]
    else:
        frames[-1][field] = value
    path.write_text(''.join(json.dumps(f)+'\n' for f in frames))
    with pytest.raises(ValueError, match='LIDAR'):
        check_scans(tmp_path, manifest, 42)


@pytest.mark.parametrize('stamp,field', [(1, 'q'), (10, 'q'), (19, 'q'), (27, 'dq'), (40, 'q')])
def test_motion_bound_to_measured_states(tmp_path, stamp, field):
    manifest, rows = record(tmp_path, 10_000_000, 41)
    rows[stamp-1][field][5] += 2.
    with pytest.raises(ValueError, match='LIDAR_MOTION'):
        audit(tmp_path, manifest, rows)


@pytest.mark.parametrize('field,value', [
    ('seq', 1), ('sim_ns', PERIOD_NS), ('epoch', 41), ('dt_ns', 4_000_000),
    ('dt_ns', 5_000_000), ('dt_ms', 5), ('steps', 39), ('steps', 41)])
def test_acquisition_uses_the_session_clock(tmp_path, field, value):
    manifest, rows = record(tmp_path, 10_000_000, 40)
    if field in manifest:
        manifest[field] = value
    else:
        path = tmp_path/'hello.json'
        path.write_text(json.dumps({**read(path), field: value}))
    with pytest.raises(ValueError, match='LIDAR'):
        audit(tmp_path, manifest, rows)


@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
def test_no_complete_interval_before_second_period(tmp_path, dt):
    manifest, rows = record(tmp_path, dt, 2*(PERIOD_NS//dt)-1)
    assert read(tmp_path/'lidar_summary.json')['frames'] == 0
    with pytest.raises(ValueError, match='LIDAR'):
        audit(tmp_path, manifest, rows)
