"""Independently clip each native square against the frozen continuous footprint."""
import json
from pathlib import Path
import sys

import numpy as np


def clipped_area(i, j, bounds):
    x, y = -.745+i*.01, -.985+j*.01
    points = np.array([(x,y), (x+.01,y), (x+.01,y+.01), (x,y+.01)])
    for axis in (0, 1):
        for side, direction in enumerate((1, -1)):
            edge = bounds[side][axis]
            clipped = []
            a = points[-1]
            for b in points:
                inside = direction*(b[axis]-edge) >= 0
                if inside != (direction*(a[axis]-edge) >= 0):
                    clipped.append(a+(b-a)*(edge-a[axis])/(b[axis]-a[axis]))
                if inside:
                    clipped.append(b)
                a = b
            if not clipped:
                return 0.
            points = clipped
    return abs(sum(a[0]*b[1]-b[0]*a[1] for a, b in zip(points, points[1:]+points[:1])))/2


phase, oracle = sys.argv[1], Path(sys.argv[2])
reference = json.loads((oracle/'initial/result.json').read_text())['cases']
first = Path('C1' if phase == 'perf' else 'candidate')
reports = json.loads((first/'support.json').read_text())
native = json.loads((first/'native.json').read_text())
masks = np.load(first/'support.npz')
records = {}
for file in sorted(Path().glob('*/metrics.json')):
    folder = file.parent
    row = json.loads(file.read_text())
    row['p95_ms'] = {k: np.percentile(v, 95) for k, v in row['samples_ms'].items()}
    records[folder.name] = row
    for name in ('native.bin', 'native.json'):
        assert (folder/name).read_bytes() == (first/name).read_bytes(), (folder, name)
    if not folder.name.startswith(('P', 'parent')):
        assert (folder/'support.json').read_bytes() == (first/'support.json').read_bytes()
assert len(reports) == 6
for key, report in reports.items():
    assert report['native']['reason'] == native[key]['reason'] == 'unknown_above_floor'
    np.testing.assert_allclose(report['native']['support_ratio'], native[key]['support_ratio'])
    print(key, report['native']['support_ratio'], report['near'])
for case in 'AB':
    for plane in ('1','3'):
        target = reference[case]['p'+plane+'_ring4']
        r = reports[case+'_'+target['best_id']]
        area = sum(clipped_area(i,j,r['bounds']) for j,i in np.argwhere(masks[plane]))
        ratio = r['planes'][plane]['estimated']
        np.testing.assert_allclose(area, ratio*r['area_m2'], atol=1e-10, rtol=0)
        np.testing.assert_allclose(ratio, target['maximum'], atol=1e-6, rtol=0)
        print(case, plane, ratio)
a = reports['A_c012_058_f0_h0']
z = masks['z']
wide = sum(clipped_area(i,j,a['bounds']) for j,i in np.argwhere(abs(z-.76)<=.010000000001))
np.testing.assert_allclose([a['native']['support_ratio'], a['near'], wide/a['area_m2'],
    reports['B_c010_008_f1_h0']['native']['support_ratio']], [.1779,.6046,.8339,.0149],
    atol=.00005, rtol=0)
with open('events.jsonl', 'w') as events, open('timings.csv', 'w') as timings:
    timings.write('case,common_s,total_s,rss_kib,max_window_p95_ms\n')
    for name, row in records.items():
        print(json.dumps(dict(case=name, **row)), file=events)
        print(name, row['common_s'], row['total_s'], row['rss_kib'],
              max(row['p95_ms'].values(), default=None), sep=',', file=timings)
if phase == 'perf':
    for field in ('common_s', 'rss_kib'):
        ratios = np.array([records[f'C{i}'][field]/records[f'P{i}'][field] for i in range(1,6)])
        median = np.median(ratios)
        records[field] = dict(ratios=ratios.tolist(), median=median, mad=np.median(abs(ratios-median)))
Path('metrics.json').write_text(json.dumps(records, indent=2))
if phase == 'perf':
    for i in range(1,6):
        row = records[f'C{i}']
        assert len(row['samples_ms']) == 6 and all(len(v)==30 for v in row['samples_ms'].values())
        assert max(row['p95_ms'].values()) <= 20
    for field, bound in [('common_s',1.10), ('rss_kib',1.15)]:
        assert records[field]['median'] + records[field]['mad'] <= bound
