"""Real ROS snapshot recorder under synthetic image load; no Gazebo/motion."""
import argparse,json,os,signal,subprocess,sys,time
from pathlib import Path

W=Path.cwd();sys.path.insert(0,str(W/'scripts/production'))
from failure_window import FailureSnapshots
from simulation import wait_owned_client,flush_sensor_snapshot,finish_failure_window

PUBLISHER='''import array,time,rclpy
from sensor_msgs.msg import Image,CameraInfo,JointState
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
rclpy.init();n=rclpy.create_node('synthetic_window_source');start=time.monotonic();last_image=last_tf=0.
pubs={name:n.create_publisher(Image,name,10) for name in ['/camera/color/image_raw','/camera/depth/image_raw','/luggage/preprocessed/camera/color/image','/luggage/preprocessed/camera/depth/image']}
ci=n.create_publisher(CameraInfo,'/camera/depth/camera_info',10);jp=n.create_publisher(JointState,'/joint_states',10);cp=n.create_publisher(Clock,'/clock',10);tp=n.create_publisher(TFMessage,'/tf',10)
rgb=Image(height=360,width=640,encoding='rgb8',step=1920,data=array.array('B',[7])*(640*360*3));depth=Image(height=360,width=640,encoding='16UC1',step=1280,data=array.array('B',[1,2])*(640*360))
def tick():
 global last_image,last_tf
 elapsed=time.monotonic()-start;stamp=n.get_clock().now().to_msg();ns=int(elapsed*1e9);stamp.sec=ns//1000000000;stamp.nanosec=ns%1000000000
 cp.publish(Clock(clock=stamp));j=JointState(name=['elfin_joint1'],position=[0.],velocity=[0.],effort=[0.]);j.header.stamp=stamp;jp.publish(j)
 if elapsed-last_tf>=.05:
  t=TransformStamped(child_frame_id='diagnostic_body');t.header.frame_id='world';t.header.stamp=stamp;t.transform.rotation.w=1.;tp.publish(TFMessage(transforms=[t]));last_tf=elapsed
 if elapsed-last_image>=1/15:
  rgb.header.stamp=depth.header.stamp=stamp;rgb.header.frame_id=depth.header.frame_id='diagnostic_optical'
  for name,p in pubs.items():p.publish(rgb if 'color' in name else depth)
  c=CameraInfo(width=640,height=360);c.header.stamp=stamp;ci.publish(c);last_image=elapsed
n.create_timer(.01,tick)
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:n.destroy_node();rclpy.shutdown()
'''
DRIVER='''import json,time,sys
from pathlib import Path
p=Path(sys.argv[1]);p.parent.mkdir();time.sleep(16);failure=time.monotonic();s=dict(stage='box1_prepare',outcome='refused',begin=failure-1,elapsed_s=1.)
def write(rows):
 t=p.with_suffix('.pending');t.write_text(json.dumps(dict(stages=rows)));t.replace(p)
write([s]);time.sleep(2);hold=dict(stage='failure_stationary_capture',outcome='running',begin=time.monotonic());write([s,hold]);time.sleep(25);hold.update(outcome='pass',elapsed_s=25.);write([s,hold])
'''

def stop(process):
 if process is not None and process.poll() is None:
  process.send_signal(signal.SIGINT)
  try:process.wait(timeout=20)
  except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=10)

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--input',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);a=parser.parse_args();mode=json.loads(a.input.read_text())['mode'];run=Path(str(a.output)+'.run').resolve();run.mkdir();(run/'manifest.json').write_text(json.dumps(dict(stages=[dict(stage='driver')])));(run/'publisher.py').write_text(PUBLISHER);(run/'driver.py').write_text(DRIVER)
 env=dict(os.environ,ROS_DOMAIN_ID='194');os.environ['ROS_DOMAIN_ID']='194';env['ROS_LOCALHOST_ONLY']='1';os.environ['ROS_LOCALHOST_ONLY']='1'
 processes=[];logs=[];probe=None
 try:
  def spawn(name,argv):
   f=(run/(name+'.log')).open('w');logs.append(f);p=subprocess.Popen(argv,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p);return p
  bag=spawn('bag',['ros2','bag','record','--snapshot-mode','--max-cache-size',str(512*1024*1024),'--use-sim-time','--output',str(run/'sensor_window'),'/camera/color/image_raw','/camera/depth/image_raw','/camera/depth/camera_info','/luggage/preprocessed/camera/color/image','/luggage/preprocessed/camera/depth/image','/joint_states','/tf','/clock'])
  publisher=spawn('publisher',[sys.executable,str(run/'publisher.py')]);metrics=spawn('metrics',[sys.executable,str(W/'scripts/production/runtime_metrics.py'),'--output',str(run/'metrics'),'--launch-pid',str(publisher.pid),'--run-root',str(run),'--disk-limit-gib','8'])
  import rclpy
  from rosbag2_interfaces.srv import Snapshot
  rclpy.init();probe=rclpy.create_node('existing_native_snapshot_probe');client=probe.create_client(Snapshot,'/rosbag2_recorder/snapshot');assert client.wait_for_service(timeout_sec=20),'service unavailable';probe.destroy_client(client)
  end=time.monotonic()+15
  while time.monotonic()<end:
   try:
    health=json.loads((run/'metrics/health.json').read_text())
    if health.get('last_sim_ns') is not None and health.get('counts',{}).get('joints',0)>0:break
   except (OSError,ValueError):pass
   time.sleep(.1)
  else:raise RuntimeError('METRICS_NOT_READY')
  driver=spawn('driver',[sys.executable,str(run/'driver.py'),str(run/'driver/manifest.json')]);owner=FailureSnapshots(run,lambda:flush_sensor_snapshot(probe));reason=wait_owned_client(driver,publisher,metrics,None,time.monotonic()+60,on_poll=owner.poll if mode=='healthy' else None);assert reason=='client_exit',reason
  final=flush_sensor_snapshot(probe);(run/'snapshot.json').write_text(json.dumps(final));assert final['success'];stop(bag);stop(metrics);stop(publisher)
  manifest=dict(missing=[]);finish_failure_window(run,manifest);result=manifest['failure_window'];result.update(native_synthetic_control=mode,snapshot_receipts=json.loads((run/'failure_snapshots.json').read_text()) if (run/'failure_snapshots.json').exists() else None,raw_run=str(run))
  a.output.write_text(json.dumps(result,indent=2));print(json.dumps(dict(verdict=result['verdict'],reasons=result['reasons'],run=str(run))));return 0 if result['verdict']=='PASS' else 1
 finally:
  for p in reversed(processes):stop(p)
  if probe is not None:probe.destroy_node();rclpy.shutdown()
  for f in logs:f.close()
if __name__=='__main__':raise SystemExit(main())
