"""Rescore archived boundary outcomes without contacting ROS."""
import json
from pathlib import Path
import sys


def first_difference(rows):
    for row in rows:
        if 'expected' in row and row['actual'] != row['expected']:
            return row
        if 'expected_max' in row and row['actual'] > row['expected_max']:
            return row


def replay():
    rows = [json.loads(line) for line in Path('cases.jsonl').read_text().splitlines()]
    assert rows
    if 'inject' in sys.argv:
        injected = dict(next(r for r in rows if r['case'] == 'early-confirm'), expected='COMPLETED')
        changed = dict(case='slow', actual=200_000_000, expected_max=100_000_000)
        assert first_difference([changed]) == changed
        rows.insert(0, injected)
    failed = first_difference(rows)
    if failed:
        print(json.dumps(failed))
        return 1
    print(len(rows), 'archived cases')
    return 0


if __name__ == '__main__':
    sys.exit(replay())
