"""Installed-node delayed TF, bounded refusal and sensor isolation; no simulator."""
import hashlib
import json
import os
import subprocess
import time

import pytest


pytestmark = pytest.mark.skipif(
    not os.environ.get('OBSERVER_SELF_MASK_EXECUTABLE'),
    reason='explicit installed native self-mask gate')


@pytest.fixture
def mask_rig(tmp_path, monkeypatch):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    import yaml

    xml = '''<robot name="wait_mask">
      <link name="base"><collision><geometry><box size="0.2 0.2 0.2"/>
      </geometry></collision></link>
      <link name="body"><collision><geometry><box size="0.2 0.2 0.2"/>
      </geometry></collision></link>
      <joint name="slide" type="prismatic"><parent link="base"/>
      <child link="body"/><axis xyz="1 0 0"/>
      <limit lower="0" upper="10" effort="1" velocity="1"/></joint>
      <link name="sensor"/><joint name="mount" type="fixed">
      <parent link="body"/><child link="sensor"/></joint>
      <link name="aux"><collision><geometry><sphere radius="0.05"/>
      </geometry></collision></link><joint name="aux_mount" type="fixed">
      <parent link="base"/><child link="aux"/><origin xyz="100 0 0"/></joint>
      </robot>'''
    params = tmp_path/'params.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': dict(
        robot_description=xml, robot_description_semantic='<robot name="wait_mask"/>',
        tf_wait_timeout_s=.5, tf_queue_size=2, tf_queue_max_bytes=1024,
        tf_poll_period_s=.01)}}))
    monkeypatch.setenv('ROS_DOMAIN_ID', '180')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    log = (tmp_path/'node.log').open('wb')
    process = subprocess.Popen([os.environ['OBSERVER_SELF_MASK_EXECUTABLE'],
        '--ros-args', '--params-file', str(params)], stdout=log,
        stderr=subprocess.STDOUT)
    context = rclpy.context.Context(); rclpy.init(context=context)
    node = rclpy.create_node('exact_acquisition_wait_test', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)

    class Rig:
        def __init__(self):
            self.statuses = []; self.outputs = {'lidar': [], 'optical': []}
            self.records = []; self.process = process
            self.inputs = {sensor: node.create_publisher(PointCloud2,
                f'/luggage/observation/{sensor}_points_unmasked', 10)
                for sensor in self.outputs}
            self.dynamic = node.create_publisher(TFMessage, '/tf', 10)
            self.static = node.create_publisher(TFMessage, '/tf_static',
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.subscriptions = [node.create_subscription(String,
                '/luggage/observation/self_mask_status', self.status, 10)]
            for sensor in self.outputs:
                self.subscriptions.append(node.create_subscription(PointCloud2,
                    f'/luggage/observation/{sensor}_points',
                    lambda msg, sensor=sensor: self.output(sensor, msg), 10))

        def save(self, label, message):
            raw = serialize_message(message)
            path = tmp_path/f'{len(self.records):04d}_{label}.cdr'
            path.write_bytes(raw)
            self.records.append(dict(file=path.name, sha256=hashlib.sha256(raw).hexdigest(),
                                     monotonic_ns=time.monotonic_ns()))

        def status(self, msg):
            self.save('status', msg); self.statuses.append(msg.data)

        def output(self, sensor, msg):
            self.save(sensor+'_output', msg); self.outputs[sensor].append(msg)

        def until(self, predicate, seconds=5):
            deadline = time.monotonic()+seconds
            while not predicate() and time.monotonic()<deadline:
                assert process.poll() is None, (tmp_path/'node.log').read_text()
                executor.spin_once(timeout_sec=.01)
            assert predicate(), self.statuses[-8:]

        def spin_for(self, seconds):
            deadline = time.monotonic()+seconds
            while time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.01)

        def transform(self, parent, child, nanoseconds=0, x=0):
            from builtin_interfaces.msg import Time
            from std_msgs.msg import Header
            msg = TransformStamped(header=Header(frame_id=parent,
                stamp=Time(sec=100, nanosec=nanoseconds)), child_frame_id=child)
            msg.transform.translation.x = float(x); msg.transform.rotation.w = 1.
            return msg

        def tf(self, nanoseconds, x):
            msg = TFMessage(transforms=[self.transform('base', 'body', nanoseconds, x)])
            self.save('tf', msg); self.dynamic.publish(msg)

        def cloud(self, nanoseconds, sensor='lidar', count=1):
            from builtin_interfaces.msg import Time
            from std_msgs.msg import Header
            from sensor_msgs.msg import PointField
            from sensor_msgs_py.point_cloud2 import create_cloud
            fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32,
                                 count=1) for i, name in enumerate(('x','y','z','intensity'))]
            return create_cloud(Header(stamp=Time(sec=100, nanosec=nanoseconds),
                frame_id='sensor'), fields, [(-1.,0.,0.,11.), (3.,0.,0.,12.)]*count)

        def send(self, cloud, sensor='lidar'):
            self.save(sensor+'_input', cloud); self.inputs[sensor].publish(cloud)

        def outputs_at(self, nanoseconds, sensor='lidar'):
            return [m for m in self.outputs[sensor] if m.header.stamp.nanosec==nanoseconds]

        def refusal_at(self, nanoseconds, reason):
            return any(f'stamp=100.{nanoseconds} ' in s and reason in s for s in self.statuses)

    rig = Rig()
    try:
        rig.until(lambda: all(p.get_subscription_count() for p in rig.inputs.values()))
        static = TFMessage(transforms=[rig.transform('body', 'sensor'),
                                      rig.transform('base', 'aux', x=100)])
        rig.save('tf_static', static); rig.static.publish(static)
        rig.tf(0, .4); rig.spin_for(.15)
        warm = rig.cloud(0); rig.send(warm)
        rig.until(lambda: bool(rig.outputs_at(0)))
        yield rig
    finally:
        (tmp_path/'boundaries.json').write_text(json.dumps(rig.records, indent=2))
        executor.shutdown(); node.destroy_node(); context.shutdown()
        process.terminate()
        try: process.wait(timeout=8)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
        log.close()


def test_delayed_dynamic_tf_uses_original_time_and_shape(mask_rig):
    from sensor_msgs_py.point_cloud2 import read_points
    rig = mask_rig
    cloud = rig.cloud(50_000_000); rig.send(cloud)
    rig.spin_for(.07)
    assert not rig.outputs_at(50_000_000), 'must not use the available older TF'
    rig.tf(50_000_000, 1.)
    rig.until(lambda: bool(rig.outputs_at(50_000_000)))
    rig.spin_for(.05)
    assert len(rig.outputs_at(50_000_000))==1
    output = rig.outputs_at(50_000_000)[0]
    assert output.header==cloud.header and output.fields==cloud.fields
    # At the requested time -1 is inside the base. At older/latest x=.4 it is not.
    assert [int(p['intensity']) for p in read_points(output)]==[12]


def test_missing_tf_expires_without_revival_and_does_not_block_camera(mask_rig):
    rig = mask_rig
    rig.send(rig.cloud(100_000_000))
    rig.send(rig.cloud(0), sensor='optical')
    rig.until(lambda: bool(rig.outputs_at(0, sensor='optical')))
    assert not rig.refusal_at(100_000_000, 'TF_WAIT_TIMEOUT')
    rig.until(lambda: rig.refusal_at(100_000_000, 'TF_WAIT_TIMEOUT'))
    assert not rig.outputs_at(100_000_000)
    rig.tf(100_000_000, 1.); rig.spin_for(.12)
    assert not rig.outputs_at(100_000_000), 'expired clouds must not revive'


def test_queue_and_byte_limits_refuse_with_original_identity(mask_rig):
    rig = mask_rig
    for stamp in (100_000_000, 200_000_000, 300_000_000):
        rig.send(rig.cloud(stamp))
    rig.until(lambda: rig.refusal_at(100_000_000, 'TF_QUEUE_FULL'))
    assert not rig.outputs_at(100_000_000)
    rig.send(rig.cloud(400_000_000, count=40))
    rig.until(lambda: rig.refusal_at(400_000_000, 'TF_QUEUE_BYTE_LIMIT'))
    assert not rig.outputs_at(400_000_000)


def test_invalid_acquisition_and_layout_keep_original_refusals(mask_rig):
    rig = mask_rig
    before = len(rig.outputs['lidar'])
    cloud = rig.cloud(0); cloud.header.stamp.sec = 0
    rig.send(cloud)
    rig.until(lambda: any('stamp=0.0 ' in s and 'nonzero acquisition stamp' in s
                          for s in rig.statuses))
    assert len(rig.outputs['lidar'])==before
    cloud = rig.cloud(500_000_000); cloud.point_step = 0
    rig.send(cloud)
    rig.until(lambda: rig.refusal_at(500_000_000, 'unsupported point layout'))
    assert len(rig.outputs['lidar'])==before


@pytest.mark.parametrize('name,value', [
    ('tf_wait_timeout_s', 0.), ('tf_wait_timeout_s', float('nan')),
    ('tf_poll_period_s', 0.), ('tf_poll_period_s', float('inf')),
    ('tf_queue_size', 0), ('tf_queue_max_bytes', 0)])
def test_invalid_tf_wait_configuration_refuses_startup(name, value, tmp_path):
    import yaml
    params = tmp_path/'invalid.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {name: value,
        'robot_description': '<robot name="invalid"><link name="base"><collision>'
            '<geometry><box size=".2 .2 .2"/></geometry></collision></link></robot>',
        'robot_description_semantic': '<robot name="invalid"/>'}}}))
    completed = subprocess.run([os.environ['OBSERVER_SELF_MASK_EXECUTABLE'],
        '--ros-args', '--params-file', str(params)], capture_output=True, timeout=8,
        env=dict(os.environ, ROS_DOMAIN_ID='180', ROS_LOCALHOST_ONLY='1'))
    (tmp_path/'node.log').write_bytes(completed.stdout+completed.stderr)
    assert completed.returncode!=0
    assert b'acquisition TF queue' in completed.stdout+completed.stderr
