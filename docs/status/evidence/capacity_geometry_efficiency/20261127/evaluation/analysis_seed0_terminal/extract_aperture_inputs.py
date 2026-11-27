"""Retain exact target/seed/scene identities for the terminal IK attempts."""
import hashlib,importlib.util,json,re
from collections import Counter
from pathlib import Path
h=Path(__file__).resolve().parent;b=h.parents[1]
s=importlib.util.spec_from_file_location('campaign',b/'engineering/campaign_report.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
bundle=json.loads((b/'contract/dispatch_bundle.json').read_text());e=m.Evidence(bundle['workspace']);e.bytes(Path(__file__));cap=e.json(h/'capture.json');native=e.json(h/'native_events.json')
rows=[json.loads(x) for x in e.bytes(h/'prepare_boundaries_terminal.jsonl').splitlines()];byfile={x['file']:x for x in rows}
from luggage_msgs.srv import RefineSnapshotToolTargetV2
out=[]
for event in native['events']:
 if event['kind']!='aperture_ik':continue
 row=byfile[event['request_file']];q=e.record(Path(cap['run'])/'runtime/prepare',row,RefineSnapshotToolTargetV2.Request)
 if q.request_id!=event['request_id'] or q.scene_sha256!=event['scene_sha256']:raise ValueError('APERTURE_REQUEST_IDENTITY_CHANGED')
 scene_sha=hashlib.sha256(bytes(q.scene_cdr)).hexdigest()
 if q.scene_sha256!=scene_sha:raise ValueError('APERTURE_SCENE_HASH_INVALID')
 phase=re.search(r':(plane|outside|inside):rpc:\d+$',q.request_id).group(1)
 target=m.pose_record(q.world_from_tool)
 canonical=json.dumps(dict(scene_sha256=scene_sha,target=target),sort_keys=True,separators=(',',':'))
 out.append(dict(request_id=q.request_id,candidate_id=event['candidate_id'],phase=phase,scene_sha256=scene_sha,
  world_from_tool=target,seed_joints=list(q.seed_joints),target_scene_identity=hashlib.sha256(canonical.encode()).hexdigest(),
  success=event['success'],reason=event['reason'],request_file=event['request_file']))
summary={phase:dict(calls=sum(x['phase']==phase for x in out),unique_scene_targets=len({x['target_scene_identity'] for x in out if x['phase']==phase}),unique_scenes=len({x['scene_sha256'] for x in out if x['phase']==phase})) for phase in ('plane','outside','inside')}
for name in ('joint_operation/aperture.py','joint_operation/aperture_geometry.py','joint_operation/planner.py'):
 e.bytes(Path(bundle['workspace'])/'src/luggage_planning/luggage_planning'/name)
e.bytes(Path(bundle['workspace'])/'src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp')
with (h/'aperture_inputs.json').open('x') as f:json.dump(dict(rows=out,summary=summary,inputs=e.sources),f,indent=2);f.write('\n')
print(json.dumps(summary,indent=2))
