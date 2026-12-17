"""Check J+ proof summaries independently of the service response."""
import csv
import json
from pathlib import Path
import sys


def pair(directory):
    root = directory/'preparation'
    with (root/'side_effects.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert {row['kind'] for row in rows} == {'registration', 'execution', 'vacuum', 'map_commit'}
    assert all(row['actual'] == '0' and row['offline_sentinel'] == '1' for row in rows)
    results = {}
    for folder in (root/'study').glob('*/summary.json'):
        report = json.loads(folder.read_text())
        assert report['diagnostic'] == 'STUDY_VERIFIED' and report['comparison_complete']
        assert len(list((folder.parent/'legs').glob('*.json'))) == 6
        assert all(scene['lost_cells'] == 0 for scene in report['scenes'])
        assert [r['heading'] for r in report['directions']] == [0, 90, 180, 270]
        assert all(not r['available'] or r['attempted'] for r in report['directions'])
        proof = json.loads((folder.parent/'validation.json').read_text())
        assert proof == report['validation']
        assert all(proof[key]['certificate_id'] for key in ('compressed', 'exact'))
        assert all(p['original'] == p['rebuilt'] for p in proof['phases'].values())
        results[report['request_id']] = report
    assert len(results) == 2
    assert len({r['source']['map_revision'] for r in results.values()}) == 2
    for i in (1, 2):
        check = json.loads((root/f'plus-{i}'/'check.json').read_text())
        assert check['reason'] == 'PLAN_NOT_CURRENTLY_ISSUED'
        report = results[f'plus-{i}-confirmed']
        times = check['seconds'], report['validation']['recheck_ns']/1e9
        print(directory.name, i, *times, sep=',')
        assert times[0] <= 30 and times[1] <= 2


if __name__ == '__main__':
    pair(Path(sys.argv[1]))
