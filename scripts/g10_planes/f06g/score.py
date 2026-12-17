"""Offline checks bind each report to its exact measured face, view and service call."""
import csv
import json
from pathlib import Path
import sys


def score(directory):
    root = directory/'preparation'
    with (root/'side_effects.csv').open() as stream:
        effects = list(csv.DictReader(stream))
    assert {r['kind'] for r in effects} == {'registration','execution','vacuum','map_commit'}
    assert all(r['actual']=='0' and r['offline_sentinel']=='1' for r in effects)
    reports = {}
    for path in root.glob('study/*/summary.json'):
        row = json.loads(path.read_text())
        assert row['session_id'] not in reports
        reports[row['session_id']] = row
        assert row['diagnostic']=='STUDY_VERIFIED' and row['comparison_complete']
        assert [r['heading'] for r in row['directions']] == [0,90,180,270]
        assert all(r['attempted'] or not r['available'] for r in row['directions'])
        proof = json.loads((path.parent/'validation.json').read_text())
        assert row['validation']==proof and proof['exact']['certificate_id'] and proof['compressed']['certificate_id']
        assert all(p['original']==p['rebuilt'] for p in proof['phases'].values())
        assert all(s['lost_cells']==0 for s in row['scenes'])
        assert len(list((path.parent/'legs').glob('*.json'))) == 6
    assert len(reports)==2
    assert len({r['mask_sha256'] for r in reports.values()})==2
    previous = 0
    for i in (1,2):
        folder = root/f'plus-{i}'
        check = json.loads((folder/'check.json').read_text())
        assert check['reason']=='PLAN_NOT_CURRENTLY_ISSUED'
        view = json.loads((folder/'browser.json').read_text())
        report = reports[view['session']]
        assert report['source']['map_revision'] > previous
        previous = report['source']['map_revision']
        assert view['face']==report['face_id'] and view['text'].count('NATIVE_RECHECK_VERIFIED')==6
        assert '不可执行' in view['text'] and 'STUDY_VERIFIED' in view['text']
        for name in ('selected.png','report.png','internal.cdr','reply.cdr'):
            assert (folder/name).stat().st_size
        frames = [json.loads(line) for part in ('initial','fresh')
                  for line in (folder/part/'observations.jsonl').read_text().splitlines()]
        assert len(frames)==10 and all(min(f['initial_iou'], f['adjacent_iou'])>=.5 for f in frames)
        assert all(a['sequence']+1==b['sequence'] and 0<b['stamp_ns']-a['stamp_ns']<=10**9
                   for a,b in zip(frames,frames[1:]))
        timing = view['seconds'], check['seconds'], report['validation']['recheck_ns']/1e9
        print(directory.name,i,*timing,sep=',',flush=True)
        assert all(0 < value <= limit for value,limit in zip(timing,(35,30,2))), timing


def compare(root):
    for i in range(2):
        def elapsed(tag,n):
            file = root/f'{tag}{n}/preparation/two.json'
            return json.loads(file.read_text())['results'][i]['elapsed_s']
        peaks = {label:max(elapsed(label,n) for n in range(1,6)) for label in 'TPC'}
        print(i+1,peaks)
        assert peaks['C'] <= 1.10*min(peaks['T'],peaks['P'])


if __name__ == '__main__':
    root = Path(sys.argv[1])
    if len(sys.argv) > 2:
        compare(root)
    else:
        score(root)
