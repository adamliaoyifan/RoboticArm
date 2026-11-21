"""Compare rebuilt scene fields with the exact previous controlled request."""
import copy, hashlib, json
from pathlib import Path
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPlanningScene
from luggage_msgs.srv import PlanSnapshotJointPathV2
from rclpy.serialization import deserialize_message as decode, serialize_message as encode
from rosidl_runtime_py.convert import message_to_ordereddict
ROOT=Path(__file__).resolve().parent
RUN=Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
scene=decode((RUN/'driver/0041_before_observe_uld_aperture_aim_response.cdr').read_bytes(),GetPlanningScene.Response).scene
goal=decode((RUN/'driver/0042_observe_uld_aperture_aim_goal.cdr').read_bytes(),MoveGroup.Goal)
for obj in goal.planning_options.planning_scene_diff.world.collision_objects:
 assert (int.from_bytes(obj.operation,'little') if isinstance(obj.operation,bytes) else int(obj.operation))==0
 scene.world.collision_objects=[x for x in scene.world.collision_objects if x.id!=obj.id]+[copy.deepcopy(obj)]
old_path=ROOT.parent/'observation_followup/native_guard_comparison02/healthy_same_state_request.cdr'
prior=decode(old_path.read_bytes(),PlanSnapshotJointPathV2.Request)
raw=bytes(prior.scene_cdr)
old_scene=decode(raw,type(scene))
current=encode(scene)
# The ROS conversion expands primitive arrays and nested fields deterministically.
a=message_to_ordereddict(scene)
b=message_to_ordereddict(old_scene)
same=a==b
changes=[i for i,(x,y) in enumerate(zip(current,raw)) if x!=y]
result=dict(semantic_fields_equal=bool(same),current_length=len(current),prior_length=len(raw),
 prior_scene_sha256=hashlib.sha256(raw).hexdigest(),rebuilt_scene_sha256=hashlib.sha256(current).hexdigest(),
 different_byte_count=len(changes),different_offsets=changes[:64],
 scope='All generated ROS message fields compared; unequal serialization bytes are not silently accepted.')
(ROOT/'scene_identity.json').write_text(json.dumps(result,indent=2)+'\n')
(ROOT/'rebuilt_scene.cdr').write_bytes(current)
(ROOT/'reused_scene.cdr').write_bytes(raw)
print(json.dumps(result))
assert same,'SCENE_FIELDS_CHANGED'
