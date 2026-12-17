"""Recheck the exact first differing cell, one-shot dispatch and recorded latency samples."""
import json
import math
from pathlib import Path
import sys

import numpy as np


def check(folder, inject=False):
    for path in sorted(folder.rglob('*.npz')):
        with np.load(path) as data:
            expected = data['expected']
            if inject:
                expected[0, 0] += 1
            for name in ['flat', 'occ']:
                actual = data[name]
                assert actual.shape == expected.shape, (path, name, 'shape')
                diff = np.nonzero(np.any(expected != actual, axis=1))[0]
                if len(diff):
                    i = diff[0]
                    raise AssertionError((path.name, name, i, expected[i], actual[i]))
    for path in folder.rglob('events.jsonl'):
        events = [json.loads(line) for line in path.read_text().splitlines()]
        for row in events:
            if row['label'] == 'confirm':
                assert row['calls'] == ['capture', 'prepare'] and row['face'] == '3'
            if 'flat' in row:
                assert row['flat'] == row['occ'] and row['bytes'] <= 256*1024
        samples = sorted(r['ms'] for r in events if 'flat' in r and r['label'] != 'warmup')
        if samples and not (path.parent/'projection.npz').exists():
            assert len(samples) == 50
            p95 = samples[math.ceil(len(samples)*.95)-1]
            print(path.parent.name, 'selection p95 ms', p95)
            assert p95 <= 200


if __name__ == '__main__':
    check(Path(__file__).parent, '--inject' in sys.argv)
