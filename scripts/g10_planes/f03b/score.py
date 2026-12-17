"""Score frozen files only, independently of the producer."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import label


phase, oracle = sys.argv[1], Path(sys.argv[2])
reference = np.load(oracle/'initial/surfaces.npz')
expected = json.loads((oracle/'heights.json').read_text())
records = {}
first = Path('C1' if phase == 'perf' else 'candidate')
base = np.load(first/'masks.npz')
for file in sorted(Path().glob('*/metrics.json')):
    folder = file.parent
    records[folder.name] = json.loads(file.read_text())
    for name in ('native.bin', 'layer.npz', 'planes.json'):
        assert (folder/name).read_bytes() == (first/name).read_bytes(), (folder, name)
    if folder.name.startswith(('P', 'parent')):
        assert not (folder/'masks.npz').exists()
        continue
    with np.load(folder/'masks.npz') as masks:
        for key in base:
            np.testing.assert_array_equal(masks[key], base[key])

planes = json.loads((first/'planes.json').read_text())['planes']
assert len(planes) == 5
profiles = []
for i, cells, bands, holes in [(1, 1372, 1563, 11), (3, 633, 967, 110)]:
    prefix = f'p{i}_'
    plane = planes[i-1]
    assert plane['cells'] == cells
    band = base[prefix+'band_mask']
    np.testing.assert_array_equal(band, reference[prefix+'band'])
    assert band.sum() == bands
    assert label(base[prefix+'mask4'])[1] == holes
    for connectivity in ('4', '8'):
        key = prefix+'ring'+connectivity
        mask = base[prefix+'mask'+connectivity]
        np.testing.assert_array_equal(mask, reference[key] & ~band)
        y, x = np.nonzero(mask)
        a, b, c = plane['normal']
        fit = (-plane['d_m']-a*(x*.01-.74)-b*(y*.01-.98))/c
        z = base[prefix+'z_container_m'][mask]
        np.testing.assert_allclose(z, fit, rtol=0, atol=1e-6)
        mm = (z-.53)*1000
        target = expected[key]
        np.testing.assert_allclose([mm.min(), mm.max()],
            [target['min_predicted_mm'], target['max_predicted_mm']], rtol=0, atol=.001)
        state = base[prefix+'native_state'][mask]
        assert np.bincount(state, minlength=4).tolist() == target['voxel_state_counts']
        np.testing.assert_array_equal(state == 1, base[prefix+'conflict'][mask])
        print(key, len(z), mm.min(), mm.max(), (state == 1).sum())
        if connectivity == '4':
            profiles.append((prefix, mm, state))

with open('events.jsonl', 'w') as events, open('timings.csv', 'w') as timings:
    timings.write('case,common_s,total_s,rss_kib,p95_ms\n')
    for name, row in records.items():
        print(json.dumps(dict(case=name, **row)), file=events)
        print(name, row['common_s'], row['total_s'], row['rss_kib'], row['p95_ms'], sep=',', file=timings)
if phase == 'perf':
    for field, bound in [('common_s', 1.10), ('rss_kib', 1.15)]:
        ratios = np.array([records[f'C{i}'][field]/records[f'P{i}'][field] for i in range(1,6)])
        median = np.median(ratios)
        mad = np.median(abs(ratios-median))
        records[field] = dict(ratios=ratios.tolist(), median=median, mad=mad)
        print(field, ratios, median, mad)
        assert median <= bound and bound-median >= mad
    for i in range(1,6):
        row = records[f'C{i}']
        assert len(row['samples_ms']) == 30 and row['p95_ms'] <= 50
if phase == 'live':
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, figsize=(9, 6), constrained_layout=True)
    for ax, (prefix, mm, state) in zip(axes, profiles):
        ax.scatter(range(len(mm)), mm, c=np.where(state == 1, 'firebrick', 'navy'))
        ax.axhline(760, ls='--', color='gray')
        ax.set(ylabel=prefix[:2]+' height above floor (mm)', xlabel='Cell index in row order')
    fig.suptitle('Estimated heights · red free voxel · blue unknown voxel')
    fig.savefig('profile.png')
Path('metrics.json').write_text(json.dumps(records, indent=2))
