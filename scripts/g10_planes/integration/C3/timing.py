"""Compare the same restored map and eight catalogs on every C3 run."""
import csv
import hashlib
import json
from pathlib import Path
from statistics import median
import sys


GROUPS = {f'{variant}-{box}' for variant in ('P1', 'P3', 'paired26', 'stress47') for box in 'AB'}


def expected_work(run):
    result = {}
    for group in GROUPS:
        data = json.loads((run / 'candidate' / f'{group}-rank.json').read_text())
        ranked = json.dumps(data['ranked'], sort_keys=True, allow_nan=False)
        result[group] = dict(
            map_id=data['collision_map'], dimensions=data['dimensions'],
            count=len(data['ranked']), shortlist=data['shortlist'],
            digest=hashlib.sha256(ranked.encode()).hexdigest())
    result['restore'] = dict(map_id=result['P3-A']['map_id'],
                             size=(run / 'input/map.checkpoint').stat().st_size)
    return result


def samples(folder, expected):
    seen = {}
    for line in (folder / 'measurements.jsonl').read_text().splitlines():
        record = json.loads(line)
        key = record.pop('group')
        duration = record.pop('ns')
        assert key not in seen and type(duration) is int and duration > 0
        assert record == expected[key], (folder, key, record, expected[key])
        seen[key] = duration
    assert seen.keys() == expected.keys()
    return seen


def compare(key, reference, candidate):
    def stats(rows):
        assert len(rows) == 5 and min(rows) > 0
        return dict(min=min(rows), median=median(rows), max=max(rows))
    a, b = stats(reference), stats(candidate)
    ratio = b['median'] / a['median']
    bounded = key == 'restore' or max(a['max'], b['max']) <= 10_000_000_000
    return dict(reference=a, candidate=b, ratio=ratio, passed=bounded and ratio <= 1.10)


def score(root, reference_run):
    expected = expected_work(reference_run)
    times = {key: dict(reference=[], candidate=[]) for key in expected}
    with (root / 'cases.jsonl').open('x') as stream:
        for run in range(6):
            for side in ('reference', 'candidate'):
                for key, ns in samples(root / f'{run}-{side}', expected).items():
                    row = dict(run=run, side=side, group=key, ns=ns, **expected[key])
                    print(json.dumps(row), file=stream)
                    if run:
                        times[key][side].append(ns)
    summary = {name: compare(name, **data) for name, data in sorted(times.items())}
    (root / 'timing.json').write_text(json.dumps(summary, indent=2))
    with (root / 'timing.csv').open('x') as stream:
        table = csv.writer(stream)
        table.writerow(['group', 'side', 'min_ns', 'median_ns', 'max_ns', 'ratio', 'passed'])
        for name, row in summary.items():
            for side in ('reference', 'candidate'):
                table.writerow([name, side, *row[side].values(), row['ratio'], row['passed']])
    failures = {name: row for name, row in summary.items() if not row['passed']}
    print('groups', len(summary), 'failures', failures)
    return int(bool(failures))


if __name__ == '__main__':
    sys.exit(score(*map(Path, sys.argv[1:])))
