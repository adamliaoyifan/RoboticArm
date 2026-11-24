"""Decode preserved failed native control; no service call or timing inference."""
import gzip,json
from pathlib import Path
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import RefineSnapshotToolTargetV2
from moveit_msgs.msg import PlanningScene
from carry_replay_inputs import BASE,sha
folder=BASE/'carry_native01';summary=json.loads((folder/'summary.json').read_text())
assert len(summary['records'])==2
records=summary['records'];messages=[]
for row,kind in zip(records,(RefineSnapshotToolTargetV2.Request,RefineSnapshotToolTargetV2.Response)):
 raw=(folder/row['file']).read_bytes();assert sha(raw)==row['stored_sha256']
 raw=gzip.decompress(raw);assert sha(raw)==row['sha256']
 messages.append(deserialize_message(raw,kind))
request,response=messages
assert all(getattr(request,k)==getattr(response,k) for k in ('request_id','snapshot_id','model_sha256','scene_sha256'))
scene=deserialize_message(bytes(request.scene_cdr),PlanningScene)
output=dict(passed=True,request_id=request.request_id,model_sha256=request.model_sha256,
 response_model_matches=True,budget_s=request.budget_s,native_elapsed_s=response.elapsed_s,
 checked_states=response.checked_states,success=response.success,complete=response.complete,reason=response.reason,
 diagnostics=response.diagnostics_json,world_collision_objects=len(scene.world.collision_objects),attached_objects=len(scene.robot_state.attached_collision_objects),
 scope='Deadline observed; stage attribution not available in this native diagnostic. Zero checks does not prove where initialization time was spent.')
with (BASE/'native_control_audit01.json').open('x') as stream:json.dump(output,stream,indent=2)
print(json.dumps(output))
