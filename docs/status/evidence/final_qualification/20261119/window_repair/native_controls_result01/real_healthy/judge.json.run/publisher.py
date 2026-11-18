import array,time,rclpy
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
