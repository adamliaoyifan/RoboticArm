#!/usr/bin/env python3
"""Tighten preserved endpoint witnesses using the snapshot observation cutoff."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
prior_path = ROOT.parent/'engineering/measured_hit_trace_typed_epoch.json'
receipts_path = ROOT/'measured_ray_cohorts/receipts.jsonl'
prior = json.loads(prior_path.read_text())
receipts = {(row['sensor'],row['stamp_ns']):row
            for row in map(json.loads, receipts_path.read_text().splitlines())
            if row['before_snapshot']}
rows = []
for target in prior['targets']:
    qualified = []
    for sample in target['samples']:
        sensor = 'livox' if 'lidar' in sample['topic'] else 'd555'
        receipt = receipts.get((sensor,sample['stamp_ns']))
        if receipt is not None:
            qualified.append(dict(sample, strict_receipt=receipt))
    rows.append(dict(index=target['index'], preserved_strict_witnesses=len(qualified),
        witnesses=qualified,
        scope='preserved sample subset; not a recount of every matching endpoint'))
result = dict(scope='identity-and-time-qualified compatible hits; not unique historical update causality',
    prior_map_revision_only_qualified_clouds=prior['stats']['qualified_clouds'],
    retained_strict_before_receipts=len(receipts),
    all_eight_have_before_snapshot_witness=all(row['preserved_strict_witnesses']>0 for row in rows),
    preserved_witnesses=sum(row['preserved_strict_witnesses'] for row in rows), targets=rows,
    inputs={str(path):hashlib.sha256(path.read_bytes()).hexdigest()
            for path in (prior_path,receipts_path)})
assert len(rows) == 8 and result['all_eight_have_before_snapshot_witness']
(ROOT/'strict_historical_witnesses.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({key:value for key,value in result.items() if key not in ('targets','inputs')}))
