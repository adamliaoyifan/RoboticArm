#!/usr/bin/env python3
"""Finalize already-complete per-frame JSONL after a NumPy JSON summary error.

No cloud/TF calculation is repeated. The original exit and all streams remain.
"""
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CASE = ROOT/'measured_ray_cohorts'
receipts = [json.loads(line) for line in (CASE/'receipts.jsonl').read_text().splitlines()]
clouds = [json.loads(line) for line in (CASE/'clouds.jsonl').read_text().splitlines()]
assert len(clouds) == 1462
assert len({row['cloud_sha256'] for row in clouds}) == len(clouds)
matched, measured, totals = set(), defaultdict(Counter), defaultdict(Counter)
for row in clouds:
    receipt = row['receipt']
    if receipt is None:
        continue
    matched.add(receipt['cdr_sha256'])
    cohort = row['sensor']+('/before' if row['before_snapshot'] else '/after_or_other_identity')
    measured[cohort]['clouds'] += 1
    if row['status'] == 'MISSING_TF':
        measured[cohort]['missing_tf'] += 1
        continue
    assert row['status'] == 'ANALYZED'
    for key in ('raw_points','filtered_points','hull_crossing_segments',
                'hull_inside_endpoints','release_crossing_segments'):
        measured[cohort][key] += row[key]
    measured[cohort]['accepted_count_mismatches'] += not row['accepted_count_parity']
    measured[cohort]['free_zero_frames'] += receipt['free_keys'] == 0
    measured[cohort]['hull_zero_frames'] += row['hull_crossing_segments'] == 0
    measured[cohort]['free_zero_but_hull_crossing_frames'] += receipt['free_keys'] == 0 and row['hull_crossing_segments'] > 0
for row in receipts:
    if row['status'] != 'INTEGRATED':
        continue
    cohort = row['sensor']+('/before' if row['before_snapshot'] else '/after_or_other_identity')
    totals[cohort]['frames'] += 1
    totals[cohort]['unmatched_cloud'] += row['cdr_sha256'] not in matched
    totals[cohort]['free_zero_frames'] += row['free_keys'] == 0
    for key in ('raw_points','accepted_points','free_keys','hit_keys','changed_keys'):
        totals[cohort][key] += row[key]
summary = dict(scope='recovered complete per-frame geometry; diagnostic intersections are not native map writes',
    original_process_exit=1, original_failure='summary serialization of NumPy int64',
    recovery_recalculates_cloud_geometry=False, clouds=len(clouds),
    native_integrations=0, admission_calls=0,
    receipts={key:dict(value) for key,value in totals.items()},
    geometry={key:dict(value) for key,value in measured.items()},
    inputs={name:hashlib.sha256((CASE/name).read_bytes()).hexdigest()
            for name in ('clouds.jsonl','receipts.jsonl')})
(ROOT/'cohort_summary_recovered.json').write_text(json.dumps(summary, indent=2)+'\n')
print(json.dumps(summary))
