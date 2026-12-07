"""Direct raster ingress and joint callback wiring, without Gazebo."""
import os
from pathlib import Path
import subprocess
import time

import pytest


@pytest.mark.skipif(not os.environ.get('LIDAR_TEST_URDF'), reason='explicit native ROS gate')
def test_direct_raster_keeps_stamp_and_payload_barrier(tmp_path, monkeypatch):
    import rclpy
    import yaml
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState, PointCloud2, PointField
    from sensor_msgs_py.point_cloud2 import create_cloud
    from std_msgs.msg import Header, String
    from luggage_msgs.srv import SetObserverPayloadMask

    monkeypatch.setenv('ROS_DOMAIN_ID', '181')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    config = {'robot_description': Path(os.environ['LIDAR_TEST_URDF']).read_text(),
              'robot_description_semantic': Path(__file__).parents[2].joinpath(
                  'elfin_moveit_config/config/S20.srdf').read_text(),
              'direct_lidar_admission': True, 'require_settled': True,
              'lidar_input_topic': '/test/direct_lidar'}
    params = tmp_path/'params.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': config}}))
    log = (tmp_path/'node.log').open('wb')
    process = subprocess.Popen([os.environ['OBSERVER_SELF_MASK_EXECUTABLE'],
                                '--ros-args', '--params-file', str(params)],
                               stdout=log, stderr=subprocess.STDOUT)
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('lidar_direct_test', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    outputs, statuses = [], []
    subs = [node.create_subscription(PointCloud2, '/luggage/observation/lidar_points', outputs.append, 10),
            node.create_subscription(String, '/luggage/observation/lidar_status', lambda msg: statuses.append(msg.data), 10)]
    joints = node.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
    clouds = node.create_publisher(PointCloud2, '/test/direct_lidar', qos_profile_sensor_data)
    client = node.create_client(SetObserverPayloadMask, '/luggage/observation/set_payload_mask')

    def feed(seconds):
        deadline = time.monotonic()+seconds
        last = None
        while time.monotonic() < deadline:
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = [f'elfin_joint{i}' for i in range(1, 7)]
            msg.position = [0., -.5, 1.73, -.5, 0., 0.]
            joints.publish(msg)
            last = msg.header.stamp
            executor.spin_once(timeout_sec=.01)
            time.sleep(.005)
        return last

    def send(stamp):
        fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                  for i, name in enumerate('xyz')]
        cloud = create_cloud(Header(stamp=stamp, frame_id='livox_frame'), fields,
                             [(10., 0., 0.), (.01, 0., 0.)])
        clouds.publish(cloud)
        return cloud

    try:
        deadline = time.monotonic()+5
        while clouds.get_subscription_count() == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert clouds.get_subscription_count() == 1
        feed(.8)
        stamp = feed(.1)
        time.sleep(.03)
        sent = send(stamp)
        feed(.15)
        assert outputs, statuses
        assert outputs[-1].header == sent.header
        assert outputs[-1].width == 1
        assert any('deskewed=0' in text and 'fk_buckets=1' in text for text in statuses)
        assert client.wait_for_service(timeout_sec=2.)
        request = SetObserverPayloadMask.Request()
        request.operation_id = 'wire-pending'
        request.state = 1
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=2.)
        assert future.result().accepted
        stamp = feed(.1)
        before = len(outputs)
        time.sleep(.03)
        send(stamp)
        feed(.15)
        assert len(outputs) == before
        assert any('PAYLOAD_PENDING' in text for text in statuses)
    finally:
        (tmp_path/'status.txt').write_text('\n'.join(statuses))
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        process.terminate()
        process.wait(timeout=5)
        log.close()
