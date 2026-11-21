"""Actual final service: exhausted state cap, nonfinite joints, wrong model."""
import copy,hashlib,json,os,signal,subprocess,time
from pathlib import Path
import rclpy,yaml
from rclpy.serialization import deserialize_message as dec,serialize_message as enc
from luggage_msgs.srv import PlanSnapshotJointPathV2 as S
root=Path.cwd();base=root/'docs/status/evidence/g11_connection_repair/20261121';out=base/'native_boundary_controls';out.mkdir(exist_ok=False);params=yaml.safe_load((base/'native_fixture04/parameters.yaml').read_text());params['snapshot_joint_path']['ros__parameters']['max_checked_states']=2;(out/'parameters.yaml').write_text(yaml.safe_dump(params))
q=dec((base/'native_fixture04/00_request.cdr').read_bytes(),S.Request);cases=[('state-cap',q,'STATE_CHECK_CAP')];q=copy.deepcopy(q);q.goal_joints[0]=float('nan');cases.append(('nonfinite',q,'INVALID_QUERY: nonfinite joints'));q=copy.deepcopy(cases[0][1]);q.model_sha256='wrong';cases.append(('model-mismatch',q,'INVALID_QUERY: identity, scene bytes or budget mismatch'))
exe=root/'install-production/luggage_planning/lib/luggage_planning/snapshot_joint_path_node';command=[str(exe),'--ros-args','--params-file',str(out/'parameters.yaml')];result=dict(command=command,exe_sha256=hashlib.sha256(exe.read_bytes()).hexdigest(),calls=[])
def save():(out/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
os.environ.update(ROS_DOMAIN_ID='178',ROS_LOCALHOST_ONLY='1');rclpy.init();node=rclpy.create_node('g11_boundary_controls');client=node.create_client(S,'/joint_operation/plan_connection');log=(out/'node.log').open('wb');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
try:
 assert client.wait_for_service(timeout_sec=20) and process.poll() is None
 for name,req,expected in cases:
  req.request_id='g11-control-'+name;(out/(name+'_request.cdr')).write_bytes(enc(req));t=time.monotonic();f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=30);assert f.done();res=f.result();(out/(name+'_response.cdr')).write_bytes(enc(res));item=dict(name=name,reason=res.reason,complete=res.complete,success=res.success,checked_states=res.checked_states,elapsed_s=res.elapsed_s,caller_s=time.monotonic()-t,diagnostics=json.loads(res.diagnostics_json));result['calls'].append(item);save();print(json.dumps(item),flush=True);assert res.reason==expected and not res.success and not res.complete and not res.geometric_path.points and res.checked_states<=2
finally:
 node.destroy_node();rclpy.shutdown()
 if process.poll() is None:
  process.send_signal(signal.SIGINT)
  try:process.wait(timeout=5)
  except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
 log.close();result.update(exit_code=process.returncode,teardown='owned native process exited');save()
