"""Decode only the captured terminal boundary window; no service clients or native calls."""
import hashlib,importlib.util,json
from collections import Counter,defaultdict
from pathlib import Path
HERE=Path(__file__).resolve().parent
BASE=HERE.parents[1]
def load(p,n):
 s=importlib.util.spec_from_file_location(n,p);v=importlib.util.module_from_spec(s);s.loader.exec_module(v);return v
m=load(BASE/'engineering/campaign_report.py','terminal_campaign');bundle=json.loads((BASE/'contract/dispatch_bundle.json').read_text());e=m.Evidence(bundle['workspace'])
e.bytes(Path(__file__));e.bytes(BASE/'engineering/campaign_report.py')
c=e.json(HERE/'capture.json');trace=e.json(HERE/'trace.json');run=Path(c['run']);directory=run/'runtime/prepare'
rows=[json.loads(x) for x in e.bytes(HERE/'prepare_boundaries_terminal.jsonl').splitlines()]
from luggage_msgs.srv import CheckGraspLocalPaths,PlanSnapshotJointPathV2,RefineSnapshotToolTargetV2,ValidateRouteV2
kinds=dict(local=CheckGraspLocalPaths,connection=PlanSnapshotJointPathV2,aperture_ik=RefineSnapshotToolTargetV2,atlas_ik=RefineSnapshotToolTargetV2,certification=ValidateRouteV2)
local_ids=[x[1] for x in trace if x[0]=='candidate_scheduled'];pending={};events=[]
for row in rows:
 name,direction=row['boundary'].rsplit('_',1)
 if name not in kinds:continue
 if direction=='request':
  if name in pending:raise ValueError('OVERLAPPING_SAME_KIND_REQUEST')
  pending[name]=row
 elif direction=='response':
  request_row=pending.pop(name);q=e.record(directory,request_row,kinds[name].Request);r=e.record(directory,row,kinds[name].Response)
  for field in ('request_id','snapshot_id','model_sha256'):
   if getattr(q,field)!=getattr(r,field):raise ValueError('NATIVE_IDENTITY_MISMATCH:'+field)
  if hasattr(q,'scene_sha256') and q.scene_sha256!=r.scene_sha256:raise ValueError('SCENE_IDENTITY_MISMATCH')
  ev=dict(kind=name,request_file=request_row['file'],response_file=row['file'],request_sha256=request_row['sha256'],response_sha256=row['sha256'],request_id=q.request_id,snapshot_id=q.snapshot_id,model_sha256=q.model_sha256,start=request_row['monotonic_ns']/1e9,end=row['monotonic_ns']/1e9,host_s=(row['monotonic_ns']-request_row['monotonic_ns'])/1e9,budget_s=float(q.budget_s),complete=r.complete,reason=r.reason,service_s=r.elapsed_s,diagnostics=json.loads(r.diagnostics_json or '{}'))
  ev['candidate_id']=next((v for v in local_ids if ':'+v in q.request_id),None)
  if hasattr(q,'scene_sha256'):ev['scene_sha256']=q.scene_sha256
  if hasattr(r,'success'):ev['success']=r.success
  if hasattr(r,'checked_states'):ev['checked_states']=r.checked_states
  if name=='local':
   ev['pick_branches']=[dict(seed_index=x.seed_index,incoming_points=len(x.incoming.points),outgoing_points=len(x.outgoing.points),incoming_start=list(x.incoming.points[0].positions),outgoing_end=list(x.outgoing.points[-1].positions)) for x in r.pick_branches]
   ev['place_branches']=[dict(seed_index=x.seed_index,incoming_points=len(x.incoming.points),outgoing_points=len(x.outgoing.points),incoming_start=list(x.incoming.points[0].positions),outgoing_end=list(x.outgoing.points[-1].positions)) for x in r.place_branches]
  if name=='connection':
   ev.update(start_joints=list(q.start_joints),goal_joints=list(q.goal_joints),path_points=len(r.geometric_path.points))
  if name in ('aperture_ik','atlas_ik'):
   ev['returned_joints']=list(r.joints)
  events.append(ev)
if pending:raise ValueError('UNANSWERED_NATIVE_REQUEST')
summary={}
for name in kinds:
 selected=[x for x in events if x['kind']==name];spans=[(x['start'],x['end']) for x in selected]
 summary[name]=dict(calls=len(selected),host_union_s=e.records.interval_union(spans),service_sum_s=sum(x['service_s'] for x in selected),reasons=dict(Counter(x['reason'] for x in selected)),complete=dict(Counter(str(x['complete']) for x in selected)),terminal_stages=dict(Counter(x['diagnostics'].get('terminal_stage','unrecorded') for x in selected)),last_contacts=dict(Counter(x['diagnostics'].get('last_contact','unrecorded') for x in selected)))
result=dict(events=events,summary=summary,inputs=e.sources,scope='Exact terminal request/response pairs; host union and service elapsed are different clocks/boundaries and are never added.')
(HERE/'native_events.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(summary,indent=2))
print('connections',json.dumps([{k:x[k] for k in ('request_id','reason','host_s','diagnostics')} for x in events if x['kind']=='connection'],indent=2))
print('local',json.dumps([{k:x[k] for k in ('candidate_id','reason','host_s','diagnostics')} for x in events if x['kind']=='local'],indent=2))
