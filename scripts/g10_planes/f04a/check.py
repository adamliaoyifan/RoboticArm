"""Exercise the installed envelope against fresh F00 native query products."""
import csv
import gzip
import hashlib
import json
from pathlib import Path
import resource
import sys
from time import monotonic

import numpy as np
from luggage_planning.placement_prior.volume import _close_conservative_z_slits

phase, native, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
source = (native/'source.json').read_text()
assert json.loads(source)['content_sha256'] == '1bd44cbdd2697aed57ad5c53554f0633199697236b55eb2300e426b1b2de24cf'
v = np.fromfile(native/'native.bin', 'u1').reshape(159, 197, 149)
origin = np.array([-.745, -.985, .53])
reports = {}
cases = []
for name, candidate, unknown, count in [
        ('4a25856c93', 'c012_058_f0_h0', 114, 40068),
        ('0dc66dcceb', 'c010_008_f1_h0', 352, 34272)]:
    height = json.loads((native/(name+'.json')).read_text())['dims'][2]
    with gzip.open(native/(name+'.csv.gz'), 'rt') as stream:
        rows = list(csv.DictReader(stream))
    windows = np.array([(int(r['x']), int(r['y']), round(float(r['peak'])*100),
                         int(r['w']), int(r['h'])) for r in rows])
    index = next(i for i, r in enumerate(rows) if r['id'] == candidate)
    row = rows[index]
    x, y, z, w, h = windows[index]
    assert z == 77 and int(row['unknown']) == unknown and row['reason'] == 'unknown_above_floor'
    assert row['feasible'] == 'False' and (v[77:98, y:y+h, x:x+w] == 1).sum() == count
    reports[name] = row
    cases.append((height, windows, index))

if phase == 'rollback':
    (out/'metrics.json').write_text(json.dumps(reports))
    sys.exit()

from luggage_packing.height_envelope import build_height_envelope
from luggage_packing.clearance_report import clearance_report, clear_windows


def inputs(volume, identity):
    active = volume != 3
    return dict(active=active, states=np.where(active, volume, np.uint8(0)),
                closed=_close_conservative_z_slits(active & (volume != 1), active, 4),
                source=identity, origin_xyz=origin, resolution_m=.01, ceiling_z=2.117)


def independent(env):
    unknown = np.zeros(3, int)
    for y, x in np.ndindex(env.lower.shape):
        column = v[:, y, x]
        top = int(np.max(np.flatnonzero(column == 2), initial=-1)) + 1
        if top:
            unknown[:2] += [(column[:top] == 0).sum(), (column[top:] == 0).sum()]
        else:
            unknown[2] += (column == 0).sum()
        free = (column[top:] == 1) & ~env.closed[top:, y, x]
        edges = np.flatnonzero(np.diff(np.r_[False, free, False])).reshape(-1, 2) + top
        expected = max(((a, b) for a, b in edges if b-a >= 21),
                       key=lambda p: p[1]-p[0], default=(0, 0))
        assert (env.lower[y, x], env.upper[y, x]) == expected, (x, y, expected)
    reports['unknown'] = unknown.tolist()
    assert reports['unknown'] == [486283, 38600, 462245]


bound = inputs(v, source)
if phase == 'live':
    for i, (height, windows, index) in enumerate(cases):
        env = build_height_envelope(**bound, box_height_m=height)
        if i == 0:
            np.savez_compressed(out/'clearance.npz', native=v, closed=env.closed, lower=env.lower,
                                upper=env.upper, added=env.added, blocked=env.blocked)
            independent(env)
        stats = [int(mask.sum()) for mask in (env.closed, env.blocked, env.added,
                                              env.closed & ~env.blocked, ~env.active & env.blocked)]
        sha = hashlib.sha256(env.blocked.tobytes()).hexdigest()
        reports[str(i)] = dict(diff=stats, sha=sha, digest=env.digest,
                               lengths=np.bincount((env.upper-env.lower).ravel()).tolist())
        assert stats == [1130199, 1517004, 386805, 0, 0], stats
        assert sha == 'd739b177fcca863539c4697e450d1e470672493b469614f06550c4a313184097', sha
        x, y, z, w, h = windows[index]
        box = (origin + .01*np.array([x, y, z]), origin + .01*np.array([x+w, y+h, z+21]))
        result = clearance_report(env, box, source=source).nominal
        assert result.native_clear and result.simplified_clear
        modified = v.copy()
        modified[z+1, y, x] = 0
        identity = hashlib.sha256(modified).hexdigest()
        changed = build_height_envelope(**inputs(modified, identity), box_height_m=height)
        result = clearance_report(changed, box, source=identity).nominal
        assert result.unknown_inside == 1 and not result.native_clear and not result.simplified_clear
else:
    with (out/'timings.csv').open('x') as log:
        print('round,p95_s,total_s,windows,rss_kib', file=log)
        for iteration in range(7):
            times = []
            for k in range(5):
                start = monotonic()
                build_height_envelope(**bound, box_height_m=cases[k % 2][0])
                times.append(monotonic()-start)
            start = monotonic()
            rebuilt = inputs(v, source)
            results = []
            for height, windows, index in cases:
                env = build_height_envelope(**rebuilt, box_height_m=height)
                mask = clear_windows(env, windows, source=source)
                assert mask[index]
                results.append(mask)
            total = monotonic()-start
            n = sum(map(len, results))
            p95 = float(np.percentile(times, 95))
            print(iteration, p95, total, n, resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                  sep=',', file=log, flush=True)
            reports[str(iteration)] = dict(build=times, total=total, clear=[int(m.sum()) for m in results])
            assert n == 66372 and (iteration < 2 or (p95 <= 2 and total <= 5))
(out/'metrics.json').write_text(json.dumps(reports, indent=2))
