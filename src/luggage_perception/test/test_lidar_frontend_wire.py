"""Direct raster ingress and joint callback wiring, without Gazebo."""
import os
from pathlib import Path
import subprocess
import time

import pytest


@pytest.mark.skipif(not os.environ.get('LIDAR_TEST_URDF'), reason='explicit native ROS gate')
@pytest.mark.parametrize('scenario', ['baseline', 'delayed_joints', 'joint_timeout', 'timestamp_ns', 'timestamp_s', 'structure_wait'])
def test_direct_raster_keeps_stamp_and_payload_barrier(tmp_path, monkeypatch, scenario):
    import rclpy
    import yaml
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState, PointCloud2, PointField
    from sensor_msgs_py.point_cloud2 import create_cloud
    from std_msgs.msg import Header, String
    from luggage_msgs.srv import SetObserverPayloadMask

    monkeypatch.setenv('ROS_DOMAIN_ID', os.environ.get('LIDAR_TEST_ROS_DOMAIN_ID', '181'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    config = {'robot_description': Path(os.environ['LIDAR_TEST_URDF']).read_text(),
              'robot_description_semantic': Path(__file__).parents[2].joinpath(
                  'elfin_moveit_config/config/S20.srdf').read_text(),
              'direct_lidar_admission': True, 'require_settled': True,
               'lidar_input_topic': '/test/direct_lidar', 'tf_wait_timeout_s': .5,
              'point_timestamp_unit': 's' if scenario == 'timestamp_s' else 'ns'}
    if scenario.startswith('timestamp_'):
        config['require_settled'] = False
    if scenario == 'structure_wait':
        import json
        calibration = tmp_path/'planes.json'
        calibration.write_text(json.dumps(dict(schema=2, reviewed=True, calibration_id='wire',
            geometry_hash='g', sensor_mount_id='m', frame='structure', planes=[dict(
                normal=[1,0,0], offset_m=-10, bounds_min=[9,-1,-1], bounds_max=[11,1,1],
                residual_min_m=-1, residual_max_m=1, range_m=[0,20])])))
        config.update(structure_calibration_file=str(calibration), structure_frame='structure',
                      structure_geometry_hash='g', structure_sensor_mount_id='m')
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

    def send(stamp, points=None):
        fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
                  for i, name in enumerate('xyz')]
        cloud = create_cloud(Header(stamp=stamp, frame_id='livox_frame'), fields,
                             points if points is not None else [(10., 0., 0.), (.01, 0., 0.)])
        clouds.publish(cloud)
        return cloud

    try:
        deadline = time.monotonic()+5
        while clouds.get_subscription_count() == 0 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert clouds.get_subscription_count() == 1
        if scenario != 'baseline':
            import re
            import struct
            from builtin_interfaces.msg import Time
            from rclpy.serialization import serialize_message
            header_ns = node.get_clock().now().nanoseconds-150_000_000
            stamp = Time(sec=header_ns//10**9, nanosec=header_ns%10**9)
            if scenario.startswith('timestamp_'):
                scale = 1e9 if scenario == 'timestamp_ns' else 1.
                fields = [PointField(name=n, offset=o, datatype=d, count=1) for n,o,d in
                          [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('tag',16,2),('line',17,2),('timestamp',18,8)]]
                raw = b''.join(struct.pack('<ffffBBd',10.,0.,0.,1.,0,0,
                    (header_ns/1e9+i*.001)*scale) for i in range(101))
                cloud = PointCloud2(header=Header(stamp=stamp, frame_id='livox_frame'),
                    height=1,width=101,fields=fields,is_bigendian=False,point_step=26,row_step=len(raw),data=raw)
                clouds.publish(cloud)
            else:
                cloud = send(stamp)
            (tmp_path/'input.cdr').write_bytes(serialize_message(cloud))
            # Deliberately deliver the original cloud before its joint bracket.
            deadline = time.monotonic()+.03
            while time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.005)
            assert not outputs
            if scenario != 'joint_timeout':
                samples = []
                for i in range(72):
                    ns = header_ns-600_000_000+i*10_000_000
                    msg = JointState(header=Header(stamp=Time(sec=ns//10**9,nanosec=ns%10**9)))
                    msg.name = [f'elfin_joint{j}' for j in range(1,7)]
                    msg.position = [0.,-.5,1.73,-.5,0.,0.]
                    if scenario.startswith('timestamp_'):
                        msg.position[0] = .31*(ns-header_ns)/1e9
                    joints.publish(msg)
                    samples.append((ns,list(msg.position)))
                    executor.spin_once(timeout_sec=.001)
                import json
                (tmp_path/'joints.json').write_text(json.dumps(samples))
            if scenario == 'structure_wait':
                from geometry_msgs.msg import TransformStamped
                from tf2_msgs.msg import TFMessage
                from rclpy.qos import QoSProfile, DurabilityPolicy
                deadline=time.monotonic()+.03
                while time.monotonic()<deadline: executor.spin_once(timeout_sec=.005)
                assert not outputs
                tfpub=node.create_publisher(TFMessage,'/tf_static',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                tf=TransformStamped(header=Header(stamp=stamp,frame_id='structure'),child_frame_id='livox_frame')
                tf.transform.rotation.w=1.
                tfpub.publish(TFMessage(transforms=[tf]))
            deadline=time.monotonic()+2.
            while not statuses and time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.01)
            assert statuses
            if scenario == 'joint_timeout':
                assert not outputs
                assert any('TF_WAIT_TIMEOUT' in text and 'JOINT_GAP' in text for text in statuses)
            else:
                deadline=time.monotonic()+1.
                expected=4 if scenario.startswith('timestamp_') else 1
                while len(outputs)<expected and time.monotonic()<deadline: executor.spin_once(timeout_sec=.01)
                assert len(outputs)==expected, statuses
                assert float(re.search(r'tf_wait_ms=([0-9.e+-]+)', statuses[-1]).group(1))>0.
                if scenario.startswith('timestamp_'):
                    for output in outputs:
                        mid=output.header.stamp.sec+output.header.stamp.nanosec/1e9
                        for i in range(output.width):
                            value=struct.unpack_from('<d',output.data,i*output.point_step+18)[0]
                            assert abs(value/scale-mid)<1e-6
                else:
                    assert outputs[0].header==cloud.header
            return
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
        # Even a completely filtered cloud must retain the acquisition barrier.
        stamp=feed(.1)
        before=len(outputs); count=len(statuses)
        send(stamp,[(.01,0.,0.)])
        feed(.15)
        assert len(outputs)==before
        assert any('PAYLOAD_PENDING' in text for text in statuses[count:])
    finally:
        (tmp_path/'status.txt').write_text('\n'.join(statuses))
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        process.terminate()
        process.wait(timeout=5)
        log.close()
