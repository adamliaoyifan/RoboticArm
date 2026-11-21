"""Exact archived native connection queries; isolated no-motion service matrix."""
import argparse,collections,copy,gzip,hashlib,json,os,signal,subprocess,time
from pathlib import Path
import rclpy,yaml
from rclpy.serialization import deserialize_message as dec,serialize_message as enc
from luggage_msgs.srv import PlanSnapshotJointPathV2 as Service
from moveit_msgs.msg import PlanningScene
from ament_index_python.packages import get_package_share_directory
p=argparse.ArgumentParser();p.add_argument('--exe',required=True);p.add_argument('--output',required=True);p.add_argument('--indices',default='all');args=p.parse_args()
root=Path.cwd();base=root/'docs/status/evidence/g10_local_check_repair/20261121/claude_eval/coverage1';out=Path(args.output).resolve();out.mkdir(parents=True,exist_ok=False)
sha=lambda b:hashlib.sha256(b).hexdigest()
rows=[json.loads(x) for x in (base/'runtime/prepare/boundaries.jsonl').read_text().splitlines()];queries=[];responses={}
def read(row,typ):
 raw=gzip.decompress((base/'runtime/prepare'/row['file']).read_bytes());assert sha(raw)==row['sha256'];return dec(raw,typ)
for row in rows:
 if row['boundary']=='connection_request':queries.append((row,read(row,Service.Request)))
 if row['boundary']=='connection_response':
  res=read(row,Service.Response);responses[res.request_id]=(row,res)
keys=collections.Counter();census=[]
for i,(row,q) in enumerate(queries):
 r,res=responses[q.request_id];key=(q.snapshot_id,q.model_sha256,q.scene_sha256,tuple(q.start_joints),tuple(q.goal_joints),sha(enc(q.path_constraints)));keys[key]+=1
 census.append(dict(index=i,request_file=row['file'],request_sha256=row['sha256'],response_file=r['file'],response_sha256=r['sha256'],request_id=q.request_id,budget_s=q.budget_s,elapsed_s=res.elapsed_s,complete=res.complete,reason=res.reason,checked=res.checked_states,diagnostics=json.loads(res.diagnostics_json),scene_sha256=q.scene_sha256,path_constraints_sha256=key[-1]))
(out.parent/'archived_connection_census.json').write_text(json.dumps(dict(calls=census,exact_unique=len(keys),exact_duplicates=sum(v-1 for v in keys.values())),indent=2)+'\n')
xml=(base/'runtime/robot.urdf').read_text();semantic=(base/'runtime/robot.srdf').read_text();kin_path=Path(get_package_share_directory('elfin_moveit_config'))/'config/kinematics.yaml';kin=kin_path.read_bytes();identity=json.loads((root/'docs/status/evidence/g10_local_check_repair/20261121/freeze/identity.json').read_text());assert identity['files'][str(kin_path)]==sha(kin)
params={'snapshot_joint_path':{'ros__parameters':{'robot_description':xml,'robot_description_semantic':semantic,'robot_description_kinematics':yaml.safe_load(kin)}}};(out/'parameters.yaml').write_text(yaml.safe_dump(params));(out/'kinematics.yaml').write_bytes(kin)
command=[str(Path(args.exe).resolve()),'--ros-args','--params-file',str(out/'parameters.yaml'),'--log-level','moveit.ompl_planning.model_based_planning_context:=debug']
manifest=dict(revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),command=command,exe_sha256=sha(Path(args.exe).read_bytes()),source_sha256=sha((root/'src/luggage_planning/src/snapshot_joint_path_node.cpp').read_bytes()),model_sha256=sha((xml+semantic).encode()),calls=[],scope='exact archived requests; unchanged budgets/scenes/joints/constraints; no simulation or physical/scored samples')
def save():(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
indices=list(range(len(queries))) if args.indices=='all' else [int(x) for x in args.indices.split(',')];save()
os.environ.update(ROS_DOMAIN_ID='178',ROS_LOCALHOST_ONLY='1');rclpy.init();node=rclpy.create_node('g11_connection_replay');client=node.create_client(Service,'/joint_operation/plan_connection');log=(out/'node.log').open('wb');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy())
try:
 assert client.wait_for_service(timeout_sec=20) and process.poll() is None
 for i in indices:
  row,req=queries[i];name=f'{i:02d}';raw=enc(req);(out/(name+'_request.cdr')).write_bytes(raw);scene=dec(bytes(req.scene_cdr),PlanningScene)
  entry=dict(index=i,request_id=req.request_id,request_sha256=sha(raw),budget_s=req.budget_s,world_objects=len(scene.world.collision_objects),original_reason=census[i]['reason']);manifest['calls'].append(entry);save();t=time.monotonic();future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=req.budget_s+25);entry['caller_s']=time.monotonic()-t
  assert future.done() and process.poll() is None,'missing native response'
  res=future.result();raw=enc(res);(out/(name+'_response.cdr')).write_bytes(raw);entry.update(response_sha256=sha(raw),reason=res.reason,success=res.success,complete=res.complete,elapsed_s=res.elapsed_s,checked_states=res.checked_states,path_points=len(res.geometric_path.points),diagnostics=json.loads(res.diagnostics_json or '{}'));save();print(json.dumps(entry),flush=True)
finally:
 node.destroy_node();rclpy.shutdown()
 if process.poll() is None:
  process.send_signal(signal.SIGINT)
  try:process.wait(timeout=5)
  except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
 log.close();manifest.update(exit_code=process.returncode,teardown='owned native process exited',capture_complete=all('response_sha256' in x for x in manifest['calls']));save()
