"""Audit archived native boundary bytes before planning any carry replay."""
import gzip,hashlib,json
from pathlib import Path
from collections import Counter,defaultdict
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2,CheckGraspLocalPaths

ROOT=Path('/home/adamliao/work/elfin_humble_ws')
old=ROOT/'docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1'
base=ROOT/'docs/status/evidence/g12_atlas_binding_repair/20261124'
folder=old/'runtime/prepare'
launch=json.loads((old/'runtime/launch.json').read_text())
rows=[json.loads(x) for x in (folder/'boundaries.jsonl').read_text().splitlines()]
sha=lambda raw:hashlib.sha256(raw).hexdigest()
def read(row,kind):
    stored=(folder/row['file']).read_bytes()
    assert sha(stored)==row['stored_sha256'],row['file']
    raw=gzip.decompress(stored)
    assert len(raw)==row['bytes'] and sha(raw)==row['sha256'],row['file']
    return deserialize_message(raw,kind)
requests={};groups=defaultdict(list);responses=Counter();local=[]
for row in rows:
    if row['boundary']=='aperture_ik_request':
        req=read(row,RefineSnapshotToolTargetV2.Request)
        assert req.model_sha256==launch['model_sha256']
        assert sha(bytes(req.scene_cdr))==req.scene_sha256
        assert req.request_id not in requests
        requests[req.request_id]=(req,row)
        group=req.request_id.split(':aperture:')[0]
        groups[group].append(dict(request_id=req.request_id,file=row['file'],sha256=row['sha256'],
            scene_sha256=req.scene_sha256,budget_s=req.budget_s,seed=list(req.seed_joints)))
    elif row['boundary']=='aperture_ik_response':
        response=read(row,RefineSnapshotToolTargetV2.Response)
        req,_=requests[response.request_id]
        for key in ('snapshot_id','model_sha256','scene_sha256'):
            assert getattr(response,key)==getattr(req,key)
        responses[response.reason]+=1
    elif row['boundary']=='local_request':
        req=read(row,CheckGraspLocalPaths.Request)
        local.append(dict(request_id=req.request_id,file=row['file'],sha256=row['sha256'],
            box_wdh=list(req.box_wdh)))
report=dict(schema='g12-carry-input-audit-v1',passed=True,
    input_manifest_sha256=sha((folder/'boundaries.jsonl').read_bytes()),model_sha256=launch['model_sha256'],
    native_ik_requests=len(requests),native_response_reasons=dict(responses),branches=len(groups),
    groups=groups,local_inputs=local,
    boundary_scope='Exact native IK requests and local geometry are durable; complete router reconstruction still needs an explicit parity control before native replay.')
with (base/'carry_inputs01.json').open('x') as stream:json.dump(report,stream,indent=2)
print(json.dumps(dict(requests=len(requests),branches=len(groups),responses=dict(responses),
    first_id=next(iter(requests)),local_ids=[r['request_id'] for r in local])))
