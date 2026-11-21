#!/usr/bin/env python3
"""Compare full captured predicate inputs before/after the cache optimization."""
import argparse
import json
from pathlib import Path

from luggage_planning.joint_operation.admission_replay import canonical, read_object

p=argparse.ArgumentParser();p.add_argument('--before',type=Path,required=True)
p.add_argument('--after',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
def records(path):
    rows=[json.loads(line) for line in (path/'captured/branches.jsonl').read_text().splitlines()]
    return [read_object(path/'captured',row['replay_sha256']) for row in rows]
before,after=records(a.before),records(a.after)
assert len(before)==len(after)
differences=[]
for index,(left,right) in enumerate(zip(before,after)):
    fields=('candidate_id','branch_id','snapshot_sha256','inputs','expected')
    mismatch=[key for key in fields if canonical(left[key])!=canonical(right[key])]
    if mismatch:differences.append(dict(index=index,fields=mismatch))
out=dict(scope='full captured input/expected parity; event timestamps excluded',
    records=len(before),mismatches=differences,passed=not differences)
a.out.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,sort_keys=True))
if differences:raise SystemExit(2)
