"""Validate merged-scene witness on original full collision scene, +/- blocker."""
import copy,hashlib,json,os,signal,subprocess,time
from pathlib import Path
import yaml,rclpy
from rclpy.serialization import deserialize_message as dec,serialize_message as enc
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene,CollisionObject,AttachedCollisionObject
from shape_msgs.msg import SolidPrimitive
from luggage_msgs.srv import CheckGraspLocalPaths,ValidateRouteV2
from luggage_planning.placement_prior.contracts import Snapshot,Transform
from luggage_planning.joint_operation.geometric_check import geometric_check_request
root=Path.cwd();base=root/'docs/status/evidence/g10_local_check_repair/20261121';out=base/'native_witness_validation';out.mkdir(exist_ok=False)
original=dec((base/'native_profile/first_original10_request.cdr').read_bytes(),CheckGraspLocalPaths.Request)
response=dec((base/'native_merged/merged_0_2_response.cdr').read_bytes(),CheckGraspLocalPaths.Response);assert response.complete and response.reason=='LOCAL_PATHS_VALID'
merged=dec((base/'merged_scene.cdr').read_bytes(),PlanningScene)
def transform(p):return Transform((p.position.x,p.position.y,p.position.z),(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w))
def pose(t):
 p=Pose();p.position.x,p.position.y,p.position.z=t.translation;p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=t.quaternion_xyzw;return p
box_pose=transform(original.box_from_tcp).inverse();payload='prior-local-box';shape=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(original.box_wdh))
def phase_scene(scene,phase):
 scene=copy.deepcopy(scene)
 if phase=='carry':
  obj=CollisionObject();obj.id=payload;obj.header.frame_id='suction_contact_frame';obj.primitives=[copy.deepcopy(shape)];obj.primitive_poses=[pose(box_pose)]
  body=AttachedCollisionObject(link_name='suction_contact_frame',object=obj,touch_links=['suction_panel']);scene.robot_state.attached_collision_objects=[body]
 else:
  obj=CollisionObject();obj.id=payload;obj.header.frame_id='world';obj.operation=CollisionObject.ADD;obj.primitives=[copy.deepcopy(shape)];obj.primitive_poses=[copy.deepcopy(original.pick_box_world if phase=='pick' else original.place_box_world)];scene.world.collision_objects.append(obj)
 return scene
paths=[('pick_incoming','pick',response.pick_branches[0].incoming),('pick_departure','carry',response.pick_branches[0].outgoing),('place_incoming','carry',response.place_branches[0].incoming),('place_departure','place',response.place_branches[0].outgoing)]
request=ValidateRouteV2.Request(request_id='g10-original-witness',scene_revision='g9-archived',route_digest='g10-local-paths',scene_digest='g9-original-full',max_sample_dt_ns=10000000.,max_sample_step_m=0.,joint_velocity_limits=[0.]*6,joint_acceleration_limits=[0.]*6,distance_stride=100000,budget_s=10.)
for name,phase,path in paths:
 scene=phase_scene(original.scene,phase);raw=enc(scene);snap=Snapshot('g9-archived',36,'archived',original.model_sha256,Transform((0,0,0),(0,0,0,1)),b'captured-map',raw)
 part=geometric_check_request(snap,[p.positions for p in path.points],request_id=name,budget_s=10.)
 leg=part.legs[0];leg.load_state_index=len(request.load_state_scenes);leg.carrying=phase=='carry'
 if name=='pick_departure' and original.pickup_departure.support_object_id:
  leg.edge_id='pick_lift';leg.support_payload_id=payload;leg.support_object_id=original.pickup_departure.support_object_id;leg.pickup_departure=original.pickup_departure
 request.load_state_scenes.append(scene);request.legs.append(leg)
# Same stored states under both representations; one measured sample per case.
cases=[]
for name,use_merged,block in [('original_positive',False,False),('merged_positive',True,False),('original_obstacle_negative',False,True),('merged_obstacle_negative',True,True)]:
 req=copy.deepcopy(request);req.request_id=name
 if use_merged:
  voxels=[o for o in merged.world.collision_objects if o.id.startswith('placement-prior-occ-')]
  for scene in req.load_state_scenes:scene.world.collision_objects=[o for o in scene.world.collision_objects if not o.id.startswith('placement-prior-occ-')]+copy.deepcopy(voxels)
 if block:
  obj=CollisionObject();obj.id='g10_explicit_blocker';obj.header.frame_id='world';obj.operation=CollisionObject.ADD;obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.6]*3)];obj.primitive_poses=[copy.deepcopy(original.pick_approach_world)]
  for scene in req.load_state_scenes:scene.world.collision_objects.append(copy.deepcopy(obj))
 cases.append((name,req,not block))
params=yaml.safe_load((base/'native_profile/parameters.yaml').read_text());params={'validate_route_v2':params['grasp_local_check']};(out/'parameters.yaml').write_text(yaml.safe_dump(params));exe=root/'install-production/luggage_planning/lib/luggage_planning/validate_route_node';command=[str(exe),'--ros-args','--params-file',str(out/'parameters.yaml')];manifest={'command':command,'exe_sha256':hashlib.sha256(exe.read_bytes()).hexdigest(),'calls':[],'scope':'same dense local path states under original versus exact-coalesced full scenes; native collision certification, no motion'}
def save():(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
os.environ.update(ROS_DOMAIN_ID='177',ROS_LOCALHOST_ONLY='1');rclpy.init();node=rclpy.create_node('g10_native_witness');client=node.create_client(ValidateRouteV2,'/validate_route_v2');log=(out/'node.log').open('wb');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
try:
 assert client.wait_for_service(timeout_sec=20) and process.poll() is None
 for name,req,expected in cases:
  (out/(name+'_request.cdr')).write_bytes(enc(req));t=time.monotonic();future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=30);assert future.done();res=future.result();(out/(name+'_response.cdr')).write_bytes(enc(res))
  item=dict(name=name,caller_s=time.monotonic()-t,result=res.result,all_valid=res.all_valid,detail=res.detail,service_s=res.service_time_ns/1e9,legs=[dict(edge_id=l.edge_id,valid=l.valid,reason=l.reason,n_samples=l.n_samples,first_invalid_sample=l.first_invalid_sample) for l in res.leg_results],expected_valid=expected)
  manifest['calls'].append(item);save();print(json.dumps(item),flush=True);assert res.result==0 and res.all_valid==expected,item
finally:
 node.destroy_node();rclpy.shutdown()
 if process.poll() is None:
  process.send_signal(signal.SIGINT)
  try:process.wait(timeout=5)
  except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
 log.close();manifest.update(exit_code=process.returncode,teardown='owned native process stopped');save()
