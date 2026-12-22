#!/usr/bin/python3
"""Read Livox MCAP files offline. See plans/mid360-lidar/README.md."""
import argparse
import gzip
import hashlib
import json
import resource
import subprocess
import sys
import tempfile
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState, PointCloud2

HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from luggage_perception.eval.bag_mcap_source import (  # noqa: E402
    JOINT_TOPIC, LIDAR_TOPIC, LIVOX_CUSTOM_SCHEMA, LIDAR_SCAN_FIELDS,
    decode_lidar_scan, decode_livox_custom_cdr)

OFFSETS_MS = (-50, -20, -10, -5, -1, 0, 1, 5, 10, 20, 50)
NAMES = ['elfin_joint%d' % i for i in range(1, 7)]
BANDS = ('static', 'slow', 'fast')


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(4 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def build(folder):
    subprocess.run(['cmake', '-S', HERE, '-B', folder, '-DCMAKE_BUILD_TYPE=Release',
                    '-DPython3_EXECUTABLE=/usr/bin/python3'], check=True)
    subprocess.run(['cmake', '--build', folder, '-j3'], check=True)
    robot = folder / 'robot.urdf'
    subprocess.run(['/usr/bin/python3', PACKAGE / 'test/generate_lidar_test_robot.py',
                    ROOT / 'src', robot], check=True)
    xml = robot.read_text().replace('/luggage_description/meshes/suction_panel/',
                                    '/luggage_gazebo/models/suction_panel/collision/')
    xml = xml.replace('/luggage_description/meshes/arm_realsense/',
                      '/luggage_gazebo/models/arm_realsense/')
    robot.write_text(xml)
    return robot


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def records(path, topic):
    with path.open('rb') as stream:
        reader = make_reader(stream, validate_crcs=True)
        index = reader.get_summary()
        count = sum(index.statistics.channel_message_counts[i]
                    for i, ch in index.channels.items() if ch.topic == topic)
        n = 0
        for schema, channel, msg in reader.iter_messages(topics=[topic], log_time_order=False):
            n += 1
            yield schema.name, msg
        if not n or n != count:
            raise ValueError(f'{path} {topic} read {n} / {count}')


def joints(path):
    rows = []
    for schema, msg in records(path, JOINT_TOPIC):
        if schema != 'sensor_msgs/msg/JointState':
            raise ValueError(schema)
        j = deserialize_message(msg.data, JointState)
        if any(j.name.count(name) != 1 for name in NAMES):
            raise ValueError('six unique Elfin joints required')
        rows.append([stamp_ns(j)*1e-9, *(j.position[j.name.index(name)] for name in NAMES)])
    q = np.array(rows)
    if not np.isfinite(q).all() or np.any(np.diff(q[:, 0]) <= 0):
        raise ValueError('invalid joint positions or stamp rollback')
    return q


def cloud(schema, msg):
    if schema == LIVOX_CUSTOM_SCHEMA:
        d = decode_livox_custom_cdr(msg.data)
        if d is None or d.point_num != len(d.points) or d.timebase <= 0:
            raise ValueError('invalid CustomMsg')
        ns = d.header_stamp_ns
    elif schema == 'sensor_msgs/msg/PointCloud2':
        d = deserialize_message(msg.data, PointCloud2)
        if d.is_bigendian or d.row_step != d.point_step*d.width:
            raise ValueError('unsupported PointCloud2 layout')
        ns = stamp_ns(d)
    else:
        raise ValueError(schema)
    p = decode_lidar_scan(d)
    frame = d.frame_id if schema == LIVOX_CUSTOM_SCHEMA else d.header.frame_id
    if frame != 'livox_frame':
        raise ValueError('unexpected frame')
    if p is None or not len(p) or ns <= 0 or not np.isfinite(p['timestamp']).all():
        raise ValueError('missing point stamps')
    if np.max(np.abs(p['timestamp']-ns)) > 2e8:
        raise ValueError('expected absolute nanoseconds within 200 ms of header')
    return ns, p.astype(np.dtype(list(LIDAR_SCAN_FIELDS)), copy=False)


def motion(q, begin, end):
    if end <= begin or q[0, 0] > begin or q[-1, 0] < end:
        raise ValueError('JOINT_GAP')
    qs = q[(q[:, 0] > begin) & (q[:, 0] < end), 1:]
    endpoints = np.array([np.interp([begin, end], q[:, 0], col) for col in q[:, 1:].T]).T
    delta = float(np.ptp(np.vstack((qs, endpoints)), axis=0).max())
    speed = delta / (end-begin)
    return ('static' if delta < .002 else 'slow' if speed < .1 else 'fast'), speed


def wall(x, axis):
    # Select returns once using the uncorrected header pose in elfin_base_link.
    if axis == 1:
        return ((np.abs(x[:, 1]+2.42) < .10) & (x[:, 0] > -.85) & (x[:, 0] < .75)
                & (x[:, 2] > -.2) & (x[:, 2] < 1.1))
    return ((np.abs(x[:, 0]+1.01) < .07) & (x[:, 1] > -2.25) & (x[:, 1] < -1.1)
            & (x[:, 2] > -.2) & (x[:, 2] < 1.1))


def plane(x, axis):
    centre = x.mean(axis=0)
    a = x - centre
    values, axes = np.linalg.eigh(a.T @ a / len(x))
    if values[1] < .05**2 or abs(axes[axis, 0]) < .95:
        raise ValueError('DEGENERATE_WALL')
    n = axes[:, 0] * np.sign(axes[axis, 0])
    return n, float(-centre @ n)


def rms(v):
    return float(np.sqrt(np.mean(v*v))*1000)


def residual(x, ref):
    n, b = ref
    local, d = plane(x, np.argmax(np.abs(n)))
    return dict(fixed=rms(x @ n+b), local=rms(x @ local+d))


def score(replay, q, header, p, row, ref, axis):
    row['joint_count'] = len(q)
    if len(q) < 2:
        raise ValueError('JOINT_GAP')
    begin, end = min(header, float(p['timestamp'].min()*1e-9)), max(header, float(p['timestamp'].max()*1e-9))
    row['joint_span'] = [q[0, 0], q[-1, 0]]
    traj = [(j[0], j[1:]) for j in q]
    buf = p.tobytes()

    def project(ms, diagnostic):
        slices, corrected, data = replay.scan(traj, header, buf, ms*.001, diagnostic)
        if not ms:
            row.update(slices=slices, deskewed=corrected, kept=len(data)//56)
        return np.frombuffer(data, dtype=np.float64).reshape(-1, 7)

    try:
        band, speed = motion(q, begin, end)
        row.update(band=band, rad_s=speed)
        base = project(0, False)
        row['strict'] = 'OK'
    except RuntimeError as error:
        row['strict'] = str(error)
        if not str(error).startswith('SLICE_LIMIT_EXCEEDED'):
            raise
        base = project(0, True)
        row['diagnostic'] = 'OK'
    selected = base[wall(base[:, 1:4], axis)]
    row['wall_points'] = len(selected)
    if len(selected) < 100:
        raise ValueError('SMALL_WALL')
    if ref is None:
        if np.ptp(q[:, 1:], axis=0).max() != 0:
            raise ValueError('WAIT_STATIC_REFERENCE')
        reference = plane(selected[:, 1:4], axis)
        row['status'] = 'REFERENCE'
        return reference
    raw, corrected = selected[:, 1:4], selected[:, 4:]
    row['before'] = residual(raw, ref)
    row['after'] = residual(corrected, ref)
    row['status'] = 'SCORED'
    # Pair *all* injected offsets on precisely the same rays. Never extrapolate.
    try:
        ids = selected[:, 0].astype(int)
        sweep = {}
        constant = np.ptp(q[:, 1:], axis=0).max() == 0
        if q[0, 0] > begin-.05 or q[-1, 0] < end+.05 or np.max(np.diff(q[:, 0])) > .050002:
            raise ValueError('SWEEP_JOINT_GAP')
        for ms in OFFSETS_MS:
            if not ms or constant:
                shifted = corrected
            else:
                cloud = project(ms, row['strict'] != 'OK')
                lookup = np.full(len(p), -1, dtype=int)
                lookup[cloud[:, 0].astype(int)] = np.arange(len(cloud))
                if np.any(lookup[ids] < 0):
                    raise ValueError('SWEEP_MASK_CHANGED')
                shifted = cloud[lookup[ids], 4:]
            sweep[str(ms)] = dict(fixed=rms(shifted @ ref[0]+ref[1]),
                                  displacement=rms((shifted-corrected) @ ref[0]))
        row['offsets'] = sweep
    except (RuntimeError, ValueError) as error:
        row['sweep_error'] = str(error)
    return ref


def run_bag(job):
    path, out, folder, axis = job
    sys.path.insert(0, str(folder))
    import _deskew
    start, cpu = time.monotonic(), time.process_time()
    replay = _deskew.Replay((out / 'robot.urdf').read_text(), (out / 'S20.srdf').read_text())
    stat = path.stat()
    digest = sha(path)
    q = joints(path)
    ref = None
    trace = out / (path.stem + '.jsonl.gz')
    last = 0
    with gzip.open(trace, 'wt') as stream:
        for i, (schema, msg) in enumerate(records(path, LIDAR_TOPIC)):
            t = time.monotonic()
            ns, points = cloud(schema, msg)
            if ns <= last:
                raise ValueError('nonmonotonic cloud headers')
            last = ns
            stamp = ns*1e-9
            times = points['timestamp']*1e-9
            lo, hi = min(stamp, times.min()), max(stamp, times.max())
            left, right = np.searchsorted(q[:, 0], [lo-.11, hi+.11])
            row = dict(index=i, header_ns=ns, log_ns=msg.log_time, schema=schema,
                       points=len(points), duration_ms=float((hi-lo)*1000))
            try:
                ref = score(replay, q[left:right], stamp, points, row, ref, axis)
            except (ValueError, RuntimeError) as error:
                row['status'] = str(error)
            row['elapsed_ms'] = (time.monotonic()-t)*1000
            stream.write(json.dumps(row, allow_nan=False)+'\n')
    if ref is None or path.stat().st_mtime_ns != stat.st_mtime_ns or trace.stat().st_size > 16 << 20:
        raise ValueError('missing reference, source changed or trace over budget')
    print(path.name, i+1, 'scans', flush=True)
    return dict(path=str(path), sha256=digest, size=stat.st_size, trace=trace.name,
                scans=i+1, joints=len(q), reference=[*ref[0], ref[1]],
                elapsed_s=time.monotonic()-start, cpu_s=time.process_time()-cpu,
                peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


def summarize(rows):
    result = dict(total=len(rows), reasons=Counter(r['status'].split()[0] for r in rows))
    for band in BANDS:
        eligible = [r for r in rows if r.get('band') == band and r['status'] != 'JOINT_GAP']
        group = dict(eligible=len(eligible), strict_ok=sum(r['strict'] == 'OK' for r in eligible),
                     strict_reasons=Counter(r['strict'].split()[0] for r in eligible))
        for name, sample in [('all', eligible), ('strict', [r for r in eligible if r['strict']=='OK'])]:
            scored = [r for r in sample if r['status'] == 'SCORED']
            if not scored:
                continue
            paired = [r for r in scored if 'offsets' in r]
            metrics = dict(n=len(scored), sweep_n=len(paired),
                           speed_range=[min(r['rad_s'] for r in scored), max(r['rad_s'] for r in scored)])
            for key in ['local', 'fixed']:
                metrics[key] = {stage: np.percentile([r[stage][key] for r in scored], [50, 95]).tolist()
                                for stage in ['before', 'after']}
                delta = [r['after'][key]-r['before'][key] for r in scored]
                metrics[key]['paired_delta_p50'] = float(np.median(delta))
                metrics[key]['improved'] = sum(d < 0 for d in delta)
            if paired:
                metrics['sweep'] = {ms: {k: np.percentile([r['offsets'][str(ms)][k] for r in paired],
                                                            [50, 95]).tolist()
                                         for k in ['fixed', 'displacement']} for ms in OFFSETS_MS}
            group[name] = metrics
        result[band] = group
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path, nargs='+')
    parser.add_argument('--out', type=Path, required=True, help='new evidence directory')
    parser.add_argument('--wall', choices=['side', 'rear'], default='side',
                        help='teleop_jerk scene ROI in elfin_base_link, needs stationary visibility')
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    out = args.out.resolve()
    if args.jobs < 1 or any(not p.is_file() for p in args.bags):
        parser.error('use positive --jobs and readable MCAP files')
    if len({p.stem for p in args.bags}) != len(args.bags):
        parser.error('use distinct MCAP names')
    out.mkdir(parents=True)
    start = datetime.now(timezone.utc)
    manifest = dict(wall=args.wall, start=start.isoformat(), command=sys.argv, capture_complete=False, replay_possible=False,
                    git=subprocess.check_output(['git','rev-parse','HEAD'], cwd=ROOT, text=True).strip(),
                    dirty=len(subprocess.check_output(['git','status','--porcelain'], cwd=ROOT).splitlines()))
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2))
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        (out/'robot.urdf').write_bytes(build(folder).read_bytes())
        (out/'S20.srdf').write_bytes((ROOT/'src/elfin_moveit_config/config/S20.srdf').read_bytes())
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            bags = list(pool.map(run_bag, [(p.resolve(), out, folder, int(args.wall == 'rear')) for p in args.bags]))
    rows = []
    for bag in bags:
        with gzip.open(out/bag['trace'], 'rt') as stream:
            sample = [json.loads(line) for line in stream]
        unexpected = {r['status'] for r in sample} - {
            'SCORED', 'REFERENCE', 'JOINT_GAP', 'SMALL_WALL', 'DEGENERATE_WALL', 'WAIT_STATIC_REFERENCE'}
        if unexpected:
            raise ValueError(f'unexpected replay failures: {unexpected}')
        if len(sample) != bag['scans'] or not any(r['status']=='SCORED' for r in sample):
            raise ValueError('incomplete trace or no paired scans')
        bag['summary'] = summarize(sample)
        rows.extend(sample)
    (out/'summary.json').write_text(json.dumps(summarize(rows), indent=2))
    if sum(p.stat().st_size for p in out.iterdir()) > 70 << 20:
        raise ValueError('evidence budget exceeded')
    files = [HERE/'evaluate.py', HERE/'bindings.cpp', HERE/'CMakeLists.txt',
             *sorted((PACKAGE/'src').glob('lidar_fk_deskew.*')),
             *sorted((PACKAGE/'src').glob('lidar_admission_and_filter.*')),
             PACKAGE/'luggage_perception/eval/bag_mcap_source.py']
    manifest.update(end=datetime.now(timezone.utc).isoformat(), bags=bags,
                    files={p.name:sha(p) for p in out.iterdir() if p.name != 'manifest.json'},
                    sources={str(p.relative_to(ROOT)):sha(p) for p in files},
                    capture_complete=True, replay_possible=True)
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2))
    print(out/'summary.json')


if __name__ == '__main__':
    main()
