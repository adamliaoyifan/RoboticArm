"""Replay all original run03 queries; timed region excludes decode and evidence IO."""
import gzip, hashlib, importlib.util, json, resource, sys, time
from pathlib import Path
from types import SimpleNamespace as NS
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene
from luggage_planning.joint_operation import target_geometry_prefilter as new
from luggage_planning.joint_operation.scenes import _reset_payload_contacts, _pose
from luggage_planning.placement_prior.contracts import Transform
root=Path('/home/adamliao/work/elfin_humble_ws')
p=root/'docs/status/evidence/planning_optimization_0_4/20261209/recapture/runs/run03/runtime/prepare'
baseline=root/'docs/status/evidence/planning_optimization_closure/20261209/p1/prefilter_before.py'
spec=importlib.util.spec_from_file_location('original_prefilter',baseline)
old=importlib.util.module_from_spec(spec);sys.modules[spec.name]=old;spec.loader.exec_module(old)
mode=sys.argv[1];module=old if mode=='old' else new
records=[json.loads(l) for l in (p/'boundaries.jsonl').read_text().splitlines()]
def raw(r):
 data=gzip.decompress((p/r['file']).read_bytes());assert hashlib.sha256(data).hexdigest()==r['sha256'];return data
scenes={r['sha256']:raw(r) for r in records if r['boundary']=='local_bound_prefilter_scene'}
indices={};queries=[];identities=[]
flags=NS(is_diff=False,robot_state=NS(is_diff=False,attached_collision_objects=()))
for occurrence,r in enumerate(records):
 if r['boundary']!='local_bound_prefilter':continue
 row=json.loads(raw(r));key=(row['scene_sha256'],row['pickup_object_id'])
 if key not in indices:
  scene=deserialize_message(scenes[key[0]],PlanningScene)
  scene.world.collision_objects=[o for o in scene.world.collision_objects if o.id!=key[1]]
  _reset_payload_contacts(scene,key[1]);_reset_payload_contacts(scene,new.LOCAL_PAYLOAD_ID)
  indices[key]=module.TargetSceneIndex(scene)
 query=NS(scene=flags,box_wdh=row['box_wdh'],**{name:_pose(Transform(*row[name])) for name in ('box_from_tcp','place_box_world','place_entry_world')})
 queries.append((query,indices[key],row['result']));identities.append((occurrence,r['sha256']))
assert len(queries)==17636
wall=time.monotonic();cpu=time.process_time();mismatches=[]
for i,(query,index,expected) in enumerate(queries):
 actual=module.prefilter_place_targets(query,scene_index=index).record()
 if json.loads(json.dumps(actual))!=expected:mismatches.append(i)
result=dict(mode=mode,count=len(queries),cpu_s=time.process_time()-cpu,wall_s=time.monotonic()-wall,
 mismatches=mismatches,peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
 input_sha256=hashlib.sha256(json.dumps(identities).encode()).hexdigest(),module=module.__file__,
 module_sha256=hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest(),capture_complete=True,replay_possible=True)
Path(sys.argv[2]).write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
assert not mismatches
