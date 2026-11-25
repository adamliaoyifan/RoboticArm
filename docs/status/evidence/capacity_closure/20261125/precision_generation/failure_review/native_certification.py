"""Three predeclared real native controls, preserving every request and response."""
from pathlib import Path
from copy import deepcopy
import hashlib,json,os,signal,subprocess,threading,time
import yaml
import rclpy
from rclpy.serialization import deserialize_message,serialize_message
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.certification import EndpointModel
from luggage_planning.joint_operation.scenes import _box
from luggage_planning.placement_prior.contracts import Transform
r=Path(__file__).resolve().parent;out=r/'native_cert01';out.mkdir()
work=Path('/home/adamliao/.cache/elfin-capacity-precision-20261126');run=r.parent/'evaluation/original3'
xml=(run/'runtime/robot.urdf').read_text();srdf=(run/'runtime/robot.srdf').read_text()
model=EndpointModel(xml,srdf,position_tolerance_m=.002,orientation_tolerance_rad=.02)
params=out/'parameters.yaml';params.write_text(yaml.safe_dump({'validate_route_v2':{'ros__parameters':{'robot_description':xml,'robot_description_semantic':srdf}}}))
positive=deserialize_message((r/'positive_request.cdr').read_bytes(),ValidateRouteV2.Request)
reconstructed=deserialize_message((r/'reconstructed_request.cdr').read_bytes(),ValidateRouteV2.Request)
negative=deepcopy(reconstructed)
carry=next(leg for leg in negative.legs if leg.edge_id=='carry')
q=tuple(carry.sample_positions_flat[-6:]);pose=Transform.from_matrix(model.urdf.tcp(q,model.path))
negative.load_state_scenes[1].world.collision_objects.append(_box('diagnostic-injected-collision',(.2,.2,.2),pose,'world'))
cases=[('positive',positive,True),('archive_box3',reconstructed,True),('obstacle',negative,False)]
executable=work/'install-production/luggage_planning/lib/luggage_planning/validate_route_node'
identity={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__),r/'NATIVE_PLAN.md',r/'reconstructed_request.cdr',r/'positive_request.cdr',run/'runtime/robot.urdf',run/'runtime/robot.srdf',executable]}
(out/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
log=(out/'node.log').open('wb');proc=subprocess.Popen([str(executable),'--ros-args','--params-file',str(params)],env=dict(os.environ,ROS_DOMAIN_ID='174',ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
context=rclpy.context.Context();os.environ['ROS_LOCALHOST_ONLY']='1';rclpy.init(context=context,domain_id=174)
node=rclpy.create_node('archived_certification_control',context=context);executor=rclpy.executors.SingleThreadedExecutor(context=context);executor.add_node(node)
thread=threading.Thread(target=executor.spin,daemon=True);thread.start();client=node.create_client(ValidateRouteV2,'/validate_route_v2');results=[]
try:
 assert client.wait_for_service(timeout_sec=20.) and proc.poll() is None
 for name,request,expected in cases:
  request.request_id='archived-cert-control:'+name;request.budget_s=5.
  (out/(name+'_request.cdr')).write_bytes(serialize_message(request))
  start=time.monotonic();future=client.call_async(request)
  while not future.done() and time.monotonic()-start<15.:time.sleep(.01)
  assert future.done(),'transport watchdog'
  response=future.result();elapsed=time.monotonic()-start
  (out/(name+'_response.cdr')).write_bytes(serialize_message(response))
  accepted=response.result==0 and response.all_valid
  row=dict(case=name,elapsed_s=elapsed,result=response.result,all_valid=response.all_valid,detail=response.detail,model_sha256=response.model_sha256,identity_equal=response.request_id==request.request_id and response.route_digest==request.route_digest and response.scene_digest==request.scene_digest and response.model_sha256==model.model_sha256,legs=[dict(edge_id=x.edge_id,valid=x.valid,reason=x.reason,n_samples=x.n_samples,first_invalid_sample=x.first_invalid_sample,contacts=len(x.contacts)) for x in response.leg_results])
  row['passed']=row['identity_equal'] and len(response.leg_results)==len(request.legs) and accepted==expected and (expected or any('COLLISION' in x.reason for x in response.leg_results))
  results.append(row);(out/'progress.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(row),flush=True)
finally:
 executor.shutdown(timeout_sec=2.);thread.join(timeout=2.);node.destroy_node();context.shutdown()
 if proc.poll() is None:
  proc.send_signal(signal.SIGINT)
  try:proc.wait(timeout=5.)
  except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=5.)
 log.close()
 result=dict(passed=len(results)==3 and all(x['passed'] for x in results) and proc.returncode==0 and not thread.is_alive(),cases=results,native_exit=proc.returncode,worker_joined=not thread.is_alive(),scored_units=0)
 (out/'verdict.json').write_text(json.dumps(result,indent=2)+'\n')
assert identity=={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in identity}
raise SystemExit(0 if result['passed'] else 1)
