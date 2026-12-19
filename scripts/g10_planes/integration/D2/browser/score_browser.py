"""Require matched inputs, complete five-round event groups, and absolute caps."""
import csv
from collections import defaultdict
import json
from pathlib import Path
from statistics import median
import sys


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def score(out):
    groups = defaultdict(lambda: defaultdict(list))
    jobs = {}
    for run in range(6):
        for side in ('T', 'X'):
            root = out/f'{run}-{side}'
            pages = read(root/'pages.jsonl')
            assert len(pages) == 32
            for record in pages:
                key = f"{record['w']}/{record['case']}/{record['pose']}"
                identity = (record['mask'], record['count'])
                assert jobs.setdefault(key, identity) == identity
                samples = record['samples']
                assert len(samples) == 31
                for metric, limit in [('page_ms',250), ('highlight_ms',200)]:
                    if not record['count'] and metric == 'highlight_ms':
                        assert all(row[metric] is None for row in samples)
                        continue
                    times = [row[metric] for row in samples]
                    assert 0 < min(times) and max(times) <= limit
                    assert all(0 < row['bytes'] <= 262144 and row['fetch_ms'] <= 250 for row in samples)
                    groups[key+'/'+metric][side].append(times)
            lines = read(root/'lines.jsonl')
            for width in (1440,1024):
                records = [r for r in lines if r['width']==width]
                checks = [r for r in records if 'run' not in r]
                if side == 'X':
                    control, = checks
                    assert control['delayed'] == 'discarded'
                    assert all(control[k] == 'clear' for k in ('failed','disconnected','expired'))
                samples = [r for r in records if 'run' in r]
                assert [s['run'] for s in samples] == list(range(32))
                assert all(s['correct'] and s['cleared'] and s['strokes']==6 for s in samples)
                for metric in ('clear_ms','paint_ms'):
                    times = [row[metric] for row in samples[1:]]
                    assert 0 < min(times) and max(times) <= 200
                    groups[f'{width}/F06F/WDH/{metric}'][side].append(times)
    assert len(groups) == 62
    failed = []
    with (out/'timing.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['group','side','round_medians_ms','min_ms','median_ms','max_ms','ratio','passed'])
        for name, sides in sorted(groups.items()):
            data = {}
            for side, runs in sides.items():
                assert len(runs) == 6 and all(len(values)==31 for values in runs)
                data[side] = [median(values) for values in runs[1:]]
            ratio = median(data['X']) / median(data['T'])
            for side, rows in data.items():
                full = sum(sides[side][1:], [])
                writer.writerow([name, side, rows, min(full), median(rows), max(full), ratio, ratio <= 1.1])
            if ratio > 1.1:
                failed.append((name,ratio))
    print(len(groups),'event groups',failed)
    assert not failed


if __name__ == '__main__':
    score(Path(sys.argv[1]))
