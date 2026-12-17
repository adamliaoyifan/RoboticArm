"""Audit captured read-only boundaries. Timings are inclusive and may overlap."""
from collections import Counter
import argparse
import csv
import json
from pathlib import Path

PROHIBITED = ('authorize', 'execute', 'motion', 'vacuum')


def prohibited(events):
    return Counter(kind for event in events for kind in PROHIBITED
                   if kind in event.lower().split('_'))


def audit(path):
    events = Counter(json.loads(row)['boundary'] for row in
                     (path / 'boundaries/boundaries.jsonl').read_text().splitlines())
    assert not prohibited(events)
    for port in ('local', 'connection', 'certification'):
        assert events[port + '_request'] == events[port + '_response'] >= 2
    data = json.loads((path / 'two.json').read_text())
    assert len(data['results']) == 2
    for index, result in enumerate(data['results'], 1):
        assert result['elapsed_s'] <= 30 and result['review_s'] <= 20
        samples = json.loads((path / f'arrival{index}.trace.json').read_text())
        stages = Counter()
        for event in samples:
            if event[0] == 'timing':
                stages[event[2]] += event[3]
        names = ('private_scene', 'local_paths', 'carry_connection', 'whole_chain_certification')
        assert all(stages[key] > 0 for key in names)
        yield dict(run=path.parent.name, arrival=index, prepare_s=result['elapsed_s'],
                   review_s=result['review_s'], **{key+'_s': stages[key] for key in names},
                   prohibited_events=sum(prohibited(events).values()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('rounds', type=int, choices=(1, 5))
    args = parser.parse_args()
    assert prohibited([k + '_request' for k in PROHIBITED]) == Counter(PROHIBITED)
    rows = [record for i in range(1, args.rounds + 1) for mode in ('native', 'envelope')
            for record in audit(args.directory / f'{mode}-{i}' / 'preparation')]
    with (args.directory / 'summary.csv').open('x') as output:
        writer = csv.DictWriter(output, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
