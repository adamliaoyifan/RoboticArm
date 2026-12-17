"""Reconcile displayed choices with their own recorded requests and six-stage projections."""
import csv
import json
from pathlib import Path
import sys

STAGES = ['align','pick_contact','pick_lift','carry','place_release','place_retreat']


def check(screen, summary, expected, path):
    assert screen['item'] == summary['placement_id'] == expected
    assert 0 < screen['seconds'] <= 35 and 0 < summary['elapsed_ns'] <= 30*10**9
    if screen['state'] == 'VERIFIED':
        assert summary['diagnostic'] == 'STUDY_CANDIDATE_VERIFIED'
        assert 0 < summary['validation']['recheck_ns'] <= 2*10**9
        assert path == summary['path'] and [s['name'] for s in path] == STAGES
        assert all(len(s['points'])>=2 for s in path)
    else:
        assert screen['state'] == 'FAILED' and not path and summary['diagnostic'] in screen['label']


def score(root):
    with (root/'side_effects.csv').open() as stream:
        effects = list(csv.DictReader(stream))
    assert len(effects)==4 and all(x['actual']=='0' and x['offline_sentinel']=='1' for x in effects)
    sessions={}
    for path in (root/'study').glob('*/summary.json'):
        sessions[json.loads(path.read_text())['session_id']]=path.parent
    assert len(sessions)==2
    for index in [1,2]:
        box=root/f'plus-{index}'
        directory=sessions.pop(json.loads((box/'browser.json').read_text())['session'])
        winner=json.loads((directory/'catalog.json').read_text())['recommended_id']
        requests=list(directory.glob('requests/*/summary.json'))
        assert len(requests)==2
        for file in requests:
            report=json.loads(file.read_text())
            item=json.loads((file.parent/'target.json').read_text())['display']
            name='winner' if item['id']==winner else 'alternative'
            screen=json.loads((box/(name+'.json')).read_text())
            if name=='winner':
                assert screen['state']=='VERIFIED'
            trace=file.parent/'path.json'
            check(screen, report, item['id'], json.loads(trace.read_text()) if trace.exists() else [])
            print(index,name,screen['state'],round(screen['seconds'],3),sep=',')


if __name__=='__main__':
    score(Path(sys.argv[1])/'preparation')
