"""Independently validate every admitted archived edge on its original scene."""
import argparse,copy,hashlib,json,math,os,signal,subprocess,time
from pathlib import Path
import numpy as np,rclpy,yaml
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message as dec,serialize_message as enc
from luggage_msgs.srv import PlanSnapshotJointPathV2,ValidateRouteV2
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.geometric_check import geometric_check_request
from luggage_planning.placement_prior.contracts import Snapshot,Transform
p=argparse.ArgumentParser();p.add_argument('--input',default='native_final');p.add_argument('--output',default='native_validation');args=p.parse_args()
root=Path.cwd();base=root/'docs/status/evidence/g11_connection_repair/20261121';inputs=base/args.input;out=base/args.output;out.mkdir(exist_ok=False)
manifest=json.loads((inputs/'manifest.json').read_text());xmlroot=root/'docs/status/evidence/g10_local_check_repair/20261121/claude_eval/coverage1/runtime'
model=EndpointModel((xmlroot/'robot.urdf').read_text(),(xmlroot/'robot.srdf').read_text(),position_tolerance_m=1e-8,orientation_tolerance_rad=1e-8)
requests=[];pairs=[];summaries=[]
for item in manifest['calls']:
 i=item['index'];name=f'{i:02d}';q=dec((inputs/(name+'_request.cdr')).read_bytes(),PlanSnapshotJointPathV2.Request);res=dec((inputs/(name+'_response.cdr')).read_bytes(),PlanSnapshotJointPathV2.Response)
 if not res.success:
  assert not res.geometric_path.points and not res.geometric_path.joint_names
  continue
 assert res.complete and res.elapsed_s<q.budget_s and q.scene_sha256==hashlib.sha256(bytes(q.scene_cdr)).hexdigest()
 rows=[tuple(p.positions) for p in res.geometric_path.points];assert rows[0]==tuple(q.start_joints) and rows[-1]==tuple(q.goal_joints)
 assert 2<=len(rows)<=50000 and all(all(math.isfinite(v) for v in r) for r in rows)
 assert all(max(abs(a-b) for a,b in zip(left,right))<=.01+1e-10 for left,right in zip(rows,rows[1:]))
 constraints=q.path_constraints
 assert not constraints.orientation_constraints and not constraints.visibility_constraints
 max_excess=-math.inf
 for row in rows:
  for c in constraints.joint_constraints:
   value=row[int(c.joint_name.removeprefix('elfin_joint'))-1];assert -c.tolerance_below-1e-8<=value-c.position<=c.tolerance_above+1e-8
  if constraints.position_constraints:
   tool=model.urdf.tcp(row,model.path)
   for c in constraints.position_constraints:
    assert c.header.frame_id=='world' and c.link_name=='suction_contact_frame' and not c.constraint_region.meshes
    point=tool[:3,3]+tool[:3,:3]@np.array([c.target_point_offset.x,c.target_point_offset.y,c.target_point_offset.z]);valid=False
    for primitive,pose in zip(c.constraint_region.primitives,c.constraint_region.primitive_poses):
     assert primitive.type==primitive.BOX
     rotation=Rotation.from_quat([pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w]).as_matrix()
     local=rotation.T@(point-np.array([pose.position.x,pose.position.y,pose.position.z]));excess=float(max(abs(local)-np.array(primitive.dimensions)/2));max_excess=max(max_excess,excess);valid |= excess<=1e-8
    assert valid,('position constraint',i,row,max_excess)
 snap=Snapshot('g10-original-scene',0,'archived',q.model_sha256,Transform((0,0,0),(0,0,0,1)),b'bound-archived-input',bytes(q.scene_cdr))
 req=geometric_check_request(snap,rows,request_id='g11-edge-'+str(i),budget_s=10.)
 summaries.append(dict(index=i,samples=len(rows),position_constraints=len(constraints.position_constraints),max_constraint_excess_m=None if not constraints.position_constraints else max_excess))
 pairs.append(req)
for offset in range(0,len(pairs),4):
 req=copy.deepcopy(pairs[offset]);req.request_id='g11-independent-batch-'+str(offset//4);req.legs=[];req.load_state_scenes=[]
 for p in pairs[offset:offset+4]:
  leg=copy.deepcopy(p.legs[0]);leg.load_state_index=len(req.load_state_scenes);req.legs.append(leg);req.load_state_scenes.extend(copy.deepcopy(p.load_state_scenes))
 requests.append((req,True))
# Explicit negative on first admitted path; preserve all original obstacles.
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
negative=copy.deepcopy(pairs[0]);negative.request_id='g11-independent-obstacle-negative';pose=Pose();tool=model.urdf.tcp(tuple(negative.legs[0].sample_positions_flat[:6]),model.path);pose.position.x,pose.position.y,pose.position.z=map(float,tool[:3,3]);pose.orientation.w=1.
obstacle=CollisionObject(id='g11-independent-blocker',operation=CollisionObject.ADD);obstacle.header.frame_id='world';obstacle.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.4]*3)];obstacle.primitive_poses=[pose];negative.load_state_scenes[0].world.collision_objects.append(obstacle);requests.append((negative,False))
params=yaml.safe_load((inputs/'parameters.yaml').read_text());params={'validate_route_v2':params['snapshot_joint_path']};(out/'parameters.yaml').write_text(yaml.safe_dump(params));exe=root/'install-production/luggage_planning/lib/luggage_planning/validate_route_node';command=[str(exe),'--ros-args','--params-file',str(out/'parameters.yaml')];result=dict(command=command,exe_sha256=hashlib.sha256(exe.read_bytes()).hexdigest(),paths=summaries,calls=[],scope='all final admitted dense rows under exact original full scenes; independent analytic FK position constraints; native full-arm validation, no motion')
def save():(out/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
os.environ.update(ROS_DOMAIN_ID='178',ROS_LOCALHOST_ONLY='1');rclpy.init();node=rclpy.create_node('g11_independent_validation');client=node.create_client(ValidateRouteV2,'/validate_route_v2');log=(out/'node.log').open('wb');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
try:
 assert client.wait_for_service(timeout_sec=20) and process.poll() is None
 for i,(req,expected) in enumerate(requests):
  (out/f'{i:02d}_request.cdr').write_bytes(enc(req));t=time.monotonic();future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=30);assert future.done();res=future.result();(out/f'{i:02d}_response.cdr').write_bytes(enc(res));entry=dict(index=i,caller_s=time.monotonic()-t,result=res.result,all_valid=res.all_valid,expected=expected,detail=res.detail,legs=[dict(edge_id=l.edge_id,valid=l.valid,reason=l.reason,n_samples=l.n_samples,first_invalid_sample=l.first_invalid_sample) for l in res.leg_results]);result['calls'].append(entry);save();print(json.dumps(entry),flush=True);assert res.result==0 and res.all_valid==expected,entry
finally:
 node.destroy_node();rclpy.shutdown()
 if process.poll() is None:
  process.send_signal(signal.SIGINT)
  try:process.wait(timeout=5)
  except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
 log.close();result.update(exit_code=process.returncode,teardown='owned native process exited');save()
