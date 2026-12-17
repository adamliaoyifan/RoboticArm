"""Independent comparison after the replay outputs have been written."""
import csv
import gzip
import json
from pathlib import Path
import sys

import numpy as np

folder, reference = map(Path, sys.argv[1:3])
archive = reference.parent/'orin-g10-livox-v1/replay'
info = json.loads((folder/'input.json').read_text())
assert info == dict(json.loads((archive/'input.json').read_text()), read_s=info['read_s'])
assert info['frames'] == 712 and info['cropped_points'] == 1610676
assert info['matched'] == dict(INTEGRATED=335, QUEUE_FULL=371, NO_RECEIPT=2)
frames = dict(np.load(folder/'frames.npz'))
for key, value in np.load(archive/'frames.npz').items():
    np.testing.assert_array_equal(frames[key], value)
rows = [json.loads(line) for line in (folder/'trace.jsonl').read_text().splitlines()]
with gzip.open(folder/'frames.csv.gz', 'wt') as file:
    writer = csv.DictWriter(file, sorted(set().union(*rows)))
    writer.writeheader()
    writer.writerows(rows)
oracle = np.load(reference/'p3.npz')
original, holes = oracle['original'], oracle['internal_unknown']
assert (original.sum(), holes.sum()) == (633, 175)
full = np.load(folder/'maps.npz')
labels = full['labels']
mask = labels == 1+np.argmax(np.bincount(labels[original])[1:])
assert (labels.max(), mask.sum(), (mask & original).sum(), (mask & holes).sum(),
        (mask & ~(original | holes)).sum(), np.isfinite(full['height_m'][holes]).sum()
        ) == (7, 1031, 579, 168, 284, 169)
ids = np.arange(708)
groups = dict(maps=ids, integrated=ids[frames['receipt']=='INTEGRATED'],
              even=ids[::2], odd=ids[1::2], first_half=ids[:354], second_half=ids[354:])
for name, indices in groups.items():
    maps = np.load(folder/(name+'.npz'))
    np.testing.assert_array_equal(maps['height_m'], oracle[name+'_height'])
    if len(sys.argv) == 4:
        np.testing.assert_array_equal(maps['stamps_ns'], frames['stamps'][indices])
        np.testing.assert_array_equal(maps['transforms'], frames['transforms'][indices])
        np.testing.assert_array_equal(maps['frame_count'] >= 2, np.isfinite(maps['height_m']))
print('Six height masks and values, input, P3 and hole counts passed')
if len(sys.argv) == 4:
    cold = Path(sys.argv[3])
    assert (cold/'matched.jsonl').read_bytes() == (reference/'matched.jsonl').read_bytes()
    for group in ['integrated', 'all']:
        for policy in ['bounded', 'recorded']:
            name = group+'-'+policy
            def keys(path):
                return np.loadtxt(path/(name+'.csv'), delimiter=',', skiprows=1, usecols=range(4))
            np.testing.assert_array_equal(keys(cold), keys(reference))
            # Check the complete occupancy transitions, including every final class.
            assert (cold/(name+'.bin')).read_bytes() == (reference/(name+'.bin')).read_bytes()
            print(name, 'per-frame keys and transition bytes passed')
