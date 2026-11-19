"""Read-only checks on the captured successful native experiment."""
import hashlib,json
from pathlib import Path
from rclpy.serialization import deserialize_message,serialize_message
from luggage_msgs.msg import JointOperationPlanV2
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OperationIdentity
from luggage_planning.joint_operation.scenes import validate_phase_payloads
p=Path(__file__).parent/'native01'
m=json.loads((p/'manifest.json').read_text())
assert m['passed'] and m['status']=='PLAN_READY' and m['capture_complete']
assert m['teardown_exit_codes']==[0,0,0] and m['worker_stopped']
for record in m['native_records']:
 assert hashlib.sha256((p/record['file']).read_bytes()).hexdigest()==record['sha256']
def read(kind,cls):
 record=next(r for r in m['native_records'] if r['port']=='certification' and r['kind']==kind)
 return deserialize_message((p/record['file']).read_bytes(),cls)
req=read('request',ValidateRouteV2.Request);res=read('response',ValidateRouteV2.Response)
assert res.result==0 and res.all_valid
assert (req.request_id,req.route_digest,req.scene_digest)==(res.request_id,res.route_digest,res.scene_digest)
w=deserialize_message((p/'plan.cdr').read_bytes(),JointOperationPlanV2)
id=OperationIdentity(**{n:getattr(w,n) for n in OperationIdentity.__dataclass_fields__})
plan=operation_plan_from_message(w,id,w.plan_digest)
assert res.model_sha256==id.model_sha256
validate_phase_payloads(req.load_state_scenes,pickup_object_id='pickup_box',geometry=plan.predicted_attachment,world_from_pick_box=plan.world_from_pick_box,world_from_settled_box=plan.world_from_settled_box)
static=[]
for scene in req.load_state_scenes:
 static.append({o.id:hashlib.sha256(serialize_message(o)).hexdigest() for o in scene.world.collision_objects if o.id!='pickup_box'})
assert static[0]==static[1]==static[2]
assert len(plan.legs)==len(req.legs)==len(res.leg_results)==6
summary=dict(passed=True,plan_digest=plan.plan_digest,certificate_id=plan.certificate_id,phase_payloads_valid=True,unchanged_static_objects=sorted(static[0]),legs=[dict(name=l.name,phase=l.phase,knots=len(l.knots)) for l in plan.legs],native_results=[str(x) for x in res.leg_results],all_native_record_hashes_valid=True,snapshot_id=id.snapshot_id,geometry_digest=plan.predicted_attachment.digest())
(p/'audit.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({k:v for k,v in summary.items() if k!='native_results'},indent=2))
