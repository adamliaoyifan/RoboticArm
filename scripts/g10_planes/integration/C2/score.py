"""Check the fixed C2 matrix, including the warm-up outputs."""
import csv
from itertools import product
import json
import math
from pathlib import Path
from statistics import median
import sys

from scipy.spatial.transform import Rotation


def read(path):
    return json.loads(path.read_text())


def pose_error(first, second, key='position_m'):
    position = math.dist(first[key], second[key])
    a, b = (Rotation.from_quat(item['quaternion_xyzw']) for item in (first, second))
    angle = (a.inv() * b).magnitude()
    assert position <= 1e-6 and angle <= 1e-6, (key, position, angle)
    return position, angle


def frames(path, reference):
    data = read(path / 'poses.json')
    assert data['execution_authorized'] is False and data['mode'] == 'read_only'
    for key in ('pick_pose', 'contact_pose'):
        spread = data[key + '_spread_mm']
        assert spread['max_xy'] <= 50 and spread['max_z'] <= 20
    assert len(data['frames']) == 5
    times = {}
    for i, (first, row) in enumerate(zip(reference, data['frames'], strict=True)):
        stamp = row['stamp_ns']
        for key in ('stamp_ns', 'source_sha256', 'frame', 'domain_sha256', 'samples_sha256',
                    'policy_sha256', 'model', 'checked_centers', 'supported_cells', 'count'):
            assert first[key] == row[key], (stamp, key)
        assert row['count'] > 0 and row['directed']['accepted']
        assert first['candidate']['candidate_id'] == row['candidate']['candidate_id']
        errors = [pose_error(first['candidate'], row['candidate'], 'center_world')]
        errors.extend(pose_error(first[k], row[k]) for k in ('pick_pose', 'contact_pose'))
        for order, index, length in [('forward', i, 5), ('reverse', 4 - i, 5), (f'cold{i}', 0, 1)]:
            folder = path / order
            samples = read(folder / 'times_ms.json')
            assert len(samples) == length
            detail = read(folder / f'{stamp}.json')
            del detail['rejections']
            assert detail == row and (folder / f'{stamp}.npz').stat().st_size > 0
            times[f'{order}/{stamp}'] = dict(ms=samples[index], count=row['count'],
                first=row['candidate']['candidate_id'], domain=row['domain_sha256'],
                position_m=max(x for x, _ in errors), angle_rad=max(y for _, y in errors))
    assert len(times) == 15
    return times


def sessions(path):
    data = read(path / 'timing.json')
    cases = set(product(('continuous', 'request', 'event'), (True, False), (True, False)))
    expected = {(*case, g) for case in cases for g in (1, 2, 3, 4, 6, 8)}
    times = {}
    for row in data['records']:
        g = row['generation']
        expected.remove((row['mode'], row['asynchronous'], row['local'], g))
        assert row['instance_id'] == str(g)
        assert row['pca_valid'] == row['support_valid'] == (g != 6)
        assert (row['candidates'] > 0) == (g not in (3, 6))
        if g == 6:
            assert row['pca_reason'] == 'DETECT_INSTANCE_MASK_MISSING'
        elapsed = row['receipt_ns'] - row['input_ns']
        assert elapsed == row['elapsed_ns'] and elapsed > 0
        times[row['workload']] = dict(ms=elapsed / 1e6, points=row['points'],
            count=row['candidates'], reason=row['pca_reason'], support=row['support_reason'])
    for row in data['shutdown']:
        cases.remove((row['mode'], row['asynchronous'], row['local']))
        assert 0 < row['shutdown_sec'] < 2
    assert not expected and not cases and len(times) == 72
    return times


def stats(rows):
    assert len(rows) == 5 and all(math.isfinite(t) and t > 0 for t in rows)
    return dict(min=min(rows), median=median(rows), max=max(rows))


def compare(reference, candidate):
    a, b = stats(reference), stats(candidate)
    ratio = b['median'] / a['median']
    return dict(reference=a, candidate=b, ratio=ratio, passed=ratio <= 1.10)


def score(out):
    base = out / '0-reference'
    ref = read(base / 'replay/buffer-fixture/poses.json')['frames']
    baseline = sessions(base / 'detector')
    results = {}
    with (out / 'cases.jsonl').open('x') as cases:
        for number, side in product(range(6), ('reference', 'candidate')):
            path = out / f'{number}-{side}'
            current = sessions(path / 'detector')
            for name, row in current.items():
                assert all(row[k] == baseline[name][k] for k in row if k != 'ms'), (name, row)
            current.update(frames(path / 'replay/buffer-fixture', ref))
            for name, row in current.items():
                cases.write(json.dumps(dict(run=number, side=side, name=name, **row)) + '\n')
                if number:
                    runs = results.setdefault(name, dict(reference=[], candidate=[]))
                    runs[side].append(row['ms'])
    assert len(results) == 87
    summary = {key: compare(**runs) for key, runs in sorted(results.items())}
    (out / 'timing.json').write_text(json.dumps(summary, indent=2) + '\n')
    with (out / 'timing.csv').open('x') as stream:
        table = csv.writer(stream)
        table.writerow(['case', 'side', 'min_ms', 'median_ms', 'max_ms', 'ratio', 'passed'])
        for key, result in summary.items():
            for side in ('reference', 'candidate'):
                table.writerow([key, side, *result[side].values(), result['ratio'], result['passed']])
    failures = {k: v['ratio'] for k, v in summary.items() if not v['passed']}
    print('groups', len(summary), 'failures', failures)
    return int(bool(failures))


if __name__ == '__main__':
    sys.exit(score(Path(sys.argv[1])))
