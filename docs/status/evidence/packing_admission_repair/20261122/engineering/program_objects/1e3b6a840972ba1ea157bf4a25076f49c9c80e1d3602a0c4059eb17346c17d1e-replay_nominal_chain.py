#!/usr/bin/env python3
"""Replay actual nominal query and join unlike accounting units explicitly."""
import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
from pathlib import Path

from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_packing.placement_query import placement_query
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_planning.joint_operation.admission_replay import canonical, read_object

p=argparse.ArgumentParser()
p.add_argument('--run',type=Path,required=True)
p.add_argument('--store',type=Path,required=True)
p.add_argument('--snapshot',required=True)
p.add_argument('--out',type=Path,required=True)
a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
snapshot=read_object(a.store,a.snapshot)
receipt=json.loads((a.run/'build_receipt.json').read_text())
paths=['src/luggage_packing/luggage_packing/'+n+'.py' for n in
       ['placement_query','placement_solver','selected_pose_admission','horizontal_contact_support','placement_volume_query']]
paths+=['src/luggage_planning/luggage_planning/joint_operation/'+n+'.py' for n in
        ['preparation','placement_frontier','search_schedule','placement_coverage','search_accounting','placement_admission']]
identity=[]
for name in paths:
    current=hashlib.sha256(Path(name).read_bytes()).hexdigest()
    identity.append(dict(path=name,current=current,archived=receipt['source_after'].get(name),
                         same=current==receipt['source_after'].get(name)))
(a.out/'kernel_identity.json').write_text(json.dumps(identity,indent=2)+'\n')
if not all(row['same'] for row in identity):
    raise ValueError('ARCHIVED_KERNEL_MISMATCH')
request=deserialize_message((a.run/'driver/0111_prepare_request.cdr').read_bytes(),PrepareJointOperationV2.Request)
if request.slots or request.placement_task_mode:
    raise ValueError('EXPLICIT_TASK_ROUTE_REQUIRES_ITS_OWN_REPLAY')
size=(request.detection.width,request.detection.depth,request.detection.height)
surface=snapshot['surface']
queried=placement_query(surface,size,params={'top_n':len(surface['state'])*len(surface['state'][0])*4},
                        volume_verifier=KnownFreeVolume(snapshot['volume']))
with gzip.open(a.out/'nominal_query.json.gz','wb') as stream:stream.write(canonical(queried))
trace=json.loads((a.run/'driver/prepare_trace.json').read_text())
account=next(row[1] for row in trace if row[0]=='candidate_accounting')
feasible=[row for row in queried['candidates'] if row['feasible']]
query_ids={row['candidate_id'] for row in feasible}
account_ids=set(account['positions'])
progress=[row for row in trace if row[0]=='placement_frontier_progress']
last={row[1]:row[3] for row in progress}
branch_rows=[json.loads(line) for line in (a.store/'branches.jsonl').read_text().splitlines()]
sources=Counter('bound_candidate' if row['branch_id'] is not None else 'frontier_check' for row in branch_rows)
reached_release=[]
for row in branch_rows:
    record=read_object(a.store,row['replay_sha256'])
    # The recorded diagnostic detail has a reason label, not an independent
    # producer-stage identity. Join on the actual branch identity instead.
    if row['reason'] and row['reason'].startswith('release_envelope_'):
        reached_release.append(dict(replay_sha256=row['replay_sha256'],sequence=row['sequence'],
            candidate_id=row['candidate_id'],branch_id=row['branch_id'],reason=row['reason'],
            producer='bound_candidate' if row['branch_id'] is not None else 'frontier_check'))
with (a.out/'release_reason_identity_join.jsonl').open('w') as stream:
    for row in reached_release:stream.write(json.dumps(row)+'\n')
totals=defaultdict(float)
for row in trace:
    if row[0]=='timing':totals[row[2]]+=row[3]
summary=dict(snapshot=a.snapshot,kernel_identity_all_equal=True,request_size=list(size),
    nominal_enumerated=queried['candidates_enumerated'],nominal_feasible=len(feasible),
    nominal_reason_histogram=queried['reject_histogram'],
    accounting_poses=len(account_ids),query_only_ids=sorted(query_ids-account_ids),
    accounting_only_ids=sorted(account_ids-query_ids),
    frontier_geometry_cursors=len(last),frontier_admission_checks=sum(r['admission_checks'] for r in last.values()),
    frontier_pending=sum(r['pending'] or 0 for r in last.values()),
    frontier_all_exhausted=all(r['exhausted'] for r in last.values()),
    ledger_producer_counts=dict(sources),release_reason_rows=len(reached_release),
    release_reason_producers=dict(Counter(row['producer'] for row in reached_release)),
    recorded_stage_time_s=dict(totals),
    warning='nominal candidate enumeration, frontier checks and branch IDs are different units')
(a.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,sort_keys=True))
