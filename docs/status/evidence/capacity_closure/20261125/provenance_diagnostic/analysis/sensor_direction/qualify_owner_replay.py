"""Judge saved actual-O replay; never substitute the reported summary for cells."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent/'owner_replay02'
rows = []
for case in ('plane', 'raised', 'old_plane', 'old_raised', 'aligned_raised'):
    snapshots = {}
    for mode in ('analytic', 'nearest', 'interpolated'):
        snapshots[mode] = [json.loads(line) for line in
            (ROOT/(mode+'_'+case)/'snapshots.jsonl').read_text().splitlines()]
        assert len(snapshots[mode]) == 3
    for i in range(3):
        truth = {tuple(c[:3]) for c in snapshots['analytic'][i]['cells'] if c[3] == 2}
        for mode in snapshots:
            data = snapshots[mode][i]
            occupied = {tuple(c[:3]) for c in data['cells'] if c[3] == 2}
            free = {tuple(c[:3]) for c in data['cells'] if c[3] == 1}
            plane = case.endswith('plane')
            row = dict(case=case, mode=mode, frame=i+1,
                receipt_pass=data['status']=='INTEGRATED' and data['observed_revision']==i+1,
                occupied=len(occupied), known_free=len(free),
                extra_keys=sorted(occupied-truth), missing_keys=sorted(truth-occupied))
            if plane:
                row['consumer_pass'] = not occupied and bool(free)
            else:
                row['consumer_pass'] = bool(truth) and truth <= occupied
            rows.append(row)
result = dict(controls=rows, receipts_pass=all(r['receipt_pass'] for r in rows),
    analytic_pass=all(r['consumer_pass'] for r in rows if r['mode']=='analytic'),
    candidate_consumer_pass=all(r['consumer_pass'] for r in rows if r['mode']=='interpolated'),
    nearest_consumer_pass=all(r['consumer_pass'] for r in rows if r['mode']=='nearest'),
    readiness='not_evaluated', admission='not_evaluated', product='not_evaluated',
    qualification='finite actual-O consumer controls only; prior numerical failures remain')
(ROOT/'verdict.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({k:v for k,v in result.items() if k!='controls'}))
raise SystemExit(0 if result['receipts_pass'] and result['analytic_pass'] and result['candidate_consumer_pass'] else 1)
