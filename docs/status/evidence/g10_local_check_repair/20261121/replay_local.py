"""Isolated exact native G9 local request replay; no simulation or motion."""
import argparse,copy,gzip,hashlib,json,os,signal,subprocess,time
from pathlib import Path
import yaml,rclpy
from rclpy.serialization import deserialize_message,serialize_message
from luggage_msgs.srv import CheckGraspLocalPaths
from moveit_msgs.msg import PlanningScene,CollisionObject
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from ament_index_python.packages import get_package_share_directory
p=argparse.ArgumentParser();p.add_argument('--exe',required=True);p.add_argument('--output',required=True);p.add_argument('--cases',choices=['baseline','profile','merged'],required=True);a=p.parse_args()
root=Path.cwd();base=root/'docs/status/evidence/g9_view_repair/20261120/claude_eval/coverage1';out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=False)
sha=lambda b:hashlib.sha256(b).hexdigest()
rows=[json.loads(s) for s in (base/'runtime/prepare/boundaries.jsonl').read_text().splitlines()]
requests=[q for q in rows if q['boundary']=='local_request'];responses=[q for q in rows if q['boundary']=='local_response']
def read(row,typ):
 raw=gzip.decompress((base/'runtime/prepare'/row['file']).read_bytes());assert sha(raw)==row['sha256'];return deserialize_message(raw,typ)
first=read(requests[0],CheckGraspLocalPaths.Request)
no_place=next(i for i,row in enumerate(responses) if read(row,CheckGraspLocalPaths.Response).reason=='NO_PLACE_LOCAL_BRANCH')
cases=[('first_original2',first,2.),('completed_refusal2',read(requests[no_place],CheckGraspLocalPaths.Request),2.)]
if a.cases=='profile':cases.insert(1,('first_original10',first,10.))
if a.cases=='merged':
 from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX
 scene=deserialize_message((out.parent/'merged_scene.cdr').read_bytes(),PlanningScene)
 voxels=[o for o in scene.world.collision_objects if o.id.startswith(COLUMN_PREFIX)]
 cases=[]
 for i,row in enumerate(requests):
  req=read(row,CheckGraspLocalPaths.Request)
  req.scene.world.collision_objects=[o for o in req.scene.world.collision_objects if not o.id.startswith(COLUMN_PREFIX)]+copy.deepcopy(voxels)
  cases.append(('merged_'+str(i)+'_2',req,2.))
 negative=copy.deepcopy(cases[0][1]);obstacle=CollisionObject();obstacle.id='g10_pick_entry_blocker';obstacle.header.frame_id='world';obstacle.operation=CollisionObject.ADD
 obstacle.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.6]*3)];pose=copy.deepcopy(negative.pick_approach_world);obstacle.primitive_poses=[pose];negative.scene.world.collision_objects.append(obstacle)
 cases.append(('merged_explicit_pick_blocker2',negative,2.))
xml=(base/'runtime/robot.urdf').read_text();semantic=(base/'runtime/robot.srdf').read_text();kin_path=Path(get_package_share_directory('elfin_moveit_config'))/'config/kinematics.yaml';kin_bytes=kin_path.read_bytes()
params={'grasp_local_check':{'ros__parameters':{'robot_description':xml,'robot_description_semantic':semantic,'robot_description_kinematics':yaml.safe_load(kin_bytes)}}}
(out/'parameters.yaml').write_text(yaml.safe_dump(params));(out/'kinematics.yaml').write_bytes(kin_bytes)
identity=json.loads((root/'docs/status/evidence/g9_view_repair/20261120/freeze/identity.json').read_text());assert identity['files'][str(kin_path)]==sha(kin_bytes)
manifest={'revision':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),'scope':'exact archived requests; native read-only service only; no scored case','exe':str(Path(a.exe).resolve()),'exe_sha256':sha(Path(a.exe).read_bytes()),'model_sha256':sha((xml+semantic).encode()),'kinematics_file':str(kin_path),'kinematics_sha256':sha(kin_bytes),'calls':[],'started_utc':time.strftime('%Y-%m-%dT%H:%M:%SZ',time.gmtime())}
def save():(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
command=[str(Path(a.exe).resolve()),'--ros-args','--params-file',str(out/'parameters.yaml')];manifest['command']=command;save()
os.environ.update(ROS_DOMAIN_ID='177',ROS_LOCALHOST_ONLY='1');rclpy.init();node=rclpy.create_node('g10_local_replay');client=node.create_client(CheckGraspLocalPaths,'/placement_prior/check_local_paths');log=(out/'node.log').open('wb');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy())
try:
 assert client.wait_for_service(timeout_sec=20) and process.poll() is None,'service not ready'
 for name,original,budget in cases:
  req=copy.deepcopy(original);req.budget_s=budget;raw=serialize_message(req);(out/(name+'_request.cdr')).write_bytes(raw)
  entry={'name':name,'request_id':req.request_id,'request_sha256':sha(raw),'budget_s':budget,'world_objects':len(req.scene.world.collision_objects)};manifest['calls'].append(entry);save();t=time.monotonic();future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=budget+20);entry['caller_s']=time.monotonic()-t
  assert future.done() and process.poll() is None,'native response missing'
  res=future.result();raw=serialize_message(res);(out/(name+'_response.cdr')).write_bytes(raw);entry.update(response_sha256=sha(raw),reason=res.reason,complete=res.complete,elapsed_s=res.elapsed_s,pick_branches=len(res.pick_branches),place_branches=len(res.place_branches),diagnostics=json.loads(res.diagnostics_json or '{}'));save();print(json.dumps(entry),flush=True)
finally:
 node.destroy_node();rclpy.shutdown()
 if process.poll() is None:
  process.send_signal(signal.SIGINT)
  try:process.wait(timeout=5)
  except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
 log.close();manifest.update(exit_code=process.returncode,teardown='owned native process exited',capture_complete=all('response_sha256' in c for c in manifest['calls']));save()
