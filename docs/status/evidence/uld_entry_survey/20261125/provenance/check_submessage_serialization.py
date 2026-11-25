"""Diagnose submessage serialization identity only; no native call."""
import gzip, hashlib, json
from pathlib import Path
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from luggage_msgs.srv import RefineSnapshotToolTargetV2
from moveit_msgs.msg import PlanningScene
ROOT=Path('/home/adamliao/work/elfin_humble_ws')
BASE=ROOT/'docs/status/evidence/g12_atlas_native_timing/20261124'
OUT=Path(__file__).resolve().parent
sha=lambda b:hashlib.sha256(b).hexdigest()
row=next(json.loads(s) for s in (BASE/'native_call_index.jsonl').read_text().splitlines() if json.loads(s)['mode']=='online')
raw=gzip.decompress((BASE/'carry_native01'/row['request_file']).read_bytes())
assert sha(raw)==row['request_sha256']
req=deserialize_message(raw,RefineSnapshotToolTargetV2.Request)
assert sha(bytes(req.scene_cdr))==req.scene_sha256
scene=deserialize_message(bytes(req.scene_cdr),PlanningScene)
bound=json.loads((ROOT/'docs/status/evidence/g12_atlas_review_audit/20261125/bindings.json').read_text())['details'][0]
results={}
for label,obj in [('attached',scene.robot_state.attached_collision_objects[0]),('world',scene.world)]:
 copies=[serialize_message(obj) for _ in range(5)]
 results[label]=dict(expected_sha256=bound[label+'_sha256'],hashes=[sha(b) for b in copies],
  canonical_sha256=sha(json.dumps(message_to_ordereddict(obj),sort_keys=True).encode()),
  differences_between_first_and_others=[[i for i,(a,b) in enumerate(zip(copies[0],other)) if a!=b][:50] for other in copies[1:]])
 for i,raw_copy in enumerate(copies):
  (OUT/(label+str(i)+'.cdr')).write_bytes(raw_copy)
results['scene_sha256']=req.scene_sha256
with (OUT/'serialization_diagnostic.json').open('x') as f:json.dump(results,f,indent=2)
print(json.dumps(results,indent=2))
