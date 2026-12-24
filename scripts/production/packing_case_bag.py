"""Replay a frozen MCAP through the installed LiDAR front end and map owner."""

from collections import Counter, deque
from contextlib import ExitStack, contextmanager
from functools import partial
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster
import yaml

from luggage_mapping.observer import ObserverConfiguration, ObserverSnapshotPort
from luggage_msgs.srv import SetObserverPayloadMask
from luggage_perception.eval.bag_mcap_source import iter_bag_messages, find_mcap_file
from uld_occ_observer.msg import UpdateReceipt


TOPICS = ('/joint_states', '/tf', '/tf_static', '/livox/lidar')
LOOKAHEAD_NS = 50_000_000


@contextmanager
def _reserve_domain(domain):
    with socket.socket(socket.AF_UNIX) as lock:
        try:
            lock.bind(f'\0elfin-packing-replay-{domain}')
        except OSError as error:
            raise RuntimeError('BAG_DOMAIN_ALREADY_IN_USE') from error
        yield


def _front_end_status(text):
    prefix, reason = text.split(' reason=', 1)
    stamp = dict(item.split('=', 1) for item in prefix.split())['stamp']
    sec, ns = map(int, stamp.split('.'))
    # The front end writes integer nanoseconds without zero padding.
    if reason.startswith('REFUSED'):
        return sec * 10**9 + ns, 0
    if not reason.startswith('FILTERED slices='):
        raise ValueError('BAG_UNKNOWN_LIDAR_STATUS')
    return sec * 10**9 + ns, int(reason.split()[1].split('=')[1])


def _digest(path):
    result = sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(2**20), b''):
            result.update(chunk)
    return result.hexdigest()


def inventory(bag, profile):
    params = yaml.safe_load((profile / 'observer.yaml').read_text())['/**']['ros__parameters']
    files = dict(recording=Path(find_mcap_file(bag)), metadata=bag / 'metadata.yaml',
                 scene=profile / 'scene_tf.yaml', mask=profile / 'self_mask.yaml',
                 observer=profile / 'observer.yaml', geometry=Path(params['geometry_file']),
                 config=Path(params['config_file']))
    return {key: _digest(path) for key, path in files.items()}


def _scan_deadline(cloud, stamp):
    time_field = next((f for f in cloud.fields if f.name == 'timestamp'), None)
    if (not time_field or time_field.datatype != time_field.FLOAT64 or cloud.is_bigendian
            or time_field.offset + 8 > cloud.point_step or not cloud.width or not cloud.height):
        raise ValueError('LIDAR_TIMESTAMP_LAYOUT_UNSUPPORTED')
    times = np.ndarray((cloud.height, cloud.width), dtype='<f8', buffer=cloud.data,
                       offset=time_field.offset, strides=(cloud.row_step, cloud.point_step))
    if not np.isfinite(times).all():
        raise ValueError('LIDAR_TIMESTAMP_INVALID')
    return max(stamp, int(times.max())) + LOOKAHEAD_NS


def _stream_stamp(record):
    if record.topic != '/tf':
        return record.header_stamp_ns
    # TFMessage has no header. MCAP log time can lead the actual transforms.
    stamps = (t.header.stamp for t in record.message.transforms)
    return min(s.sec * 10**9 + s.nanosec for s in stamps)


def _check_transform(scene, transforms):
    expected = next(t for t in scene['static_transforms'] if t['child'] == 'container_link')
    observed = [t for t in transforms if t.child_frame_id == 'container_link']
    if len(observed) != 1 or observed[0].header.frame_id != expected['parent']:
        raise ValueError('BAG_CONTAINER_TF_MISSING_OR_AMBIGUOUS')
    pose = observed[0].transform
    t, q = pose.translation, pose.rotation
    rotation = Rotation.from_quat((q.x, q.y, q.z, q.w))
    delta = rotation.inv() * Rotation.from_euler('xyz', expected['rotation_rpy'])
    if (not np.allclose([t.x, t.y, t.z], expected['translation'], rtol=0, atol=1e-7)
            or delta.magnitude() > 1e-7):
        raise ValueError('BAG_CONTAINER_TF_MISMATCH')


@contextmanager
def _process(package, executable, params, out):
    binary = Path(get_package_prefix(package)) / 'lib' / package / executable
    with (out / (executable + '.log')).open('xb') as log:
        proc = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(params)],
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    proc.wait(timeout=5)


class BagPlayer(Node):
    def __init__(self, config, trace, frontend):
        super().__init__('packing_case_reader', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.trace = trace
        self.pub = {'/tf': self.create_publisher(TFMessage, '/tf', 100),
                    '/joint_states': self.create_publisher(JointState, '/joint_states', 100),
                    '/livox/lidar': self.create_publisher(PointCloud2, '/livox/lidar', 10)}
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.static = StaticTransformBroadcaster(self)
        self.mask = self.create_client(SetObserverPayloadMask, '/luggage/observation/set_payload_mask')
        self.last_ns = 0
        self.last_receipt = None
        self.frontend = frontend
        self.outputs = {}
        self.status = Counter()
        self.create_subscription(String, '/luggage/observation/lidar_status', self._filtered, 512)
        self.create_subscription(UpdateReceipt, '/uld_occ_observer/receipts', self._receipt, 512)
        self.port = ObserverSnapshotPort(self, configuration=config, call=self._call, static_environment=True,
            wait_for_release=partial(rclpy.spin_until_future_complete, self))

    def _filtered(self, message):
        self.frontend.write(message.data + '\n')
        stamp, count = _front_end_status(message.data)
        if stamp in self.outputs:
            raise ValueError('BAG_DUPLICATE_LIDAR_STAMP')
        self.outputs[stamp] = count

    def _receipt(self, receipt):
        self.status[receipt.status.split('.  Requested time', 1)[0]] += 1
        if receipt.status == 'INTEGRATED':
            self.last_receipt = receipt
        self.trace.write(json.dumps(dict(stamp_ns=receipt.input_stamp_ns, status=receipt.status,
                                         epoch=receipt.identity.epoch, revision=receipt.identity.map_revision,
                                         free=receipt.free_keys, hits=receipt.hit_keys)) + '\n')

    def _advance_time(self, stamp):
        if stamp > self.last_ns:
            sec, ns = divmod(stamp, 10**9)
            self.clock_pub.publish(Clock(clock=Time(sec=sec, nanosec=ns)))
            self.last_ns = stamp

    def _call(self, client, request, deadline, label, *, late_response=None):
        if not client.wait_for_service(timeout_sec=max(0., deadline - time.monotonic())):
            raise TimeoutError(label)
        pending = client.call_async(request)
        rclpy.spin_until_future_complete(self, pending, timeout_sec=max(0., deadline - time.monotonic()))
        if not pending.done():
            if late_response:
                pending.add_done_callback(lambda f: late_response(f.result()))
            raise TimeoutError(label)
        return pending.result()

    def _start(self, start, children):
        end = time.monotonic() + 30
        while not (self.mask.service_is_ready() and self.port.clients['get_snapshot'].service_is_ready()
                   and all(pub.get_subscription_count() for pub in self.pub.values())):
            if any(p.poll() is not None for p in children):
                raise RuntimeError('BAG_CHILD_EXITED')
            if time.monotonic() >= end:
                raise TimeoutError('BAG_ROS_DISCOVERY_TIMEOUT')
            rclpy.spin_once(self, timeout_sec=.05)
        self._advance_time(start)
        request = SetObserverPayloadMask.Request()
        request.state = request.NONE
        request.operation_id = 'joint-operation-unloaded-startup'
        request.tool_frame = 'suction_panel'
        response = self._call(self.mask, request, end, 'payload mask')
        if not response.accepted:
            raise ValueError('BAG_UNLOADED_REFUSED:' + response.reason)

    def _release(self, pending, now):
        while pending and pending[0][0] <= now:
            release, record = pending.popleft()
            self._advance_time(release)
            self.pub[record.topic].publish(record.message)
            end = time.monotonic() + 1.
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=.01)
                if record.header_stamp_ns in self.outputs and self.status.total() >= sum(self.outputs.values()):
                    break

    def replay(self, bag, scene, children, counts, start, revision):
        self._start(start, children)
        seen = Counter()
        pending = deque()
        transforms = []
        progress = {'/joint_states': 0, '/tf': 0}
        for record in iter_bag_messages(str(bag), topics=TOPICS):
            topic = record.topic
            seen[topic] += 1
            if topic == '/tf_static':
                transforms.extend(record.message.transforms)
                self.static.sendTransform(record.message.transforms)
                continue
            stamp = _stream_stamp(record)
            if topic == '/livox/lidar':
                pending.append((_scan_deadline(record.message, stamp), record))
            else:
                self._advance_time(stamp)
                self.pub[topic].publish(record.message)
                # SensorDataQoS readers keep only five samples. Avoid flooding them
                # with a full scan of joint history in one MCAP read burst.
                time.sleep(.003)
                progress[topic] = max(progress[topic], stamp)
                self._release(pending, min(progress.values()))
            rclpy.spin_once(self, timeout_sec=0.)
        if seen != counts:
            raise ValueError('BAG_STREAM_COUNT_MISMATCH:' + str(seen))
        _check_transform(scene, transforms)
        self._release(pending, float('inf'))
        end = time.monotonic() + 1.
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)
        if not self.last_receipt:
            raise ValueError('BAG_NO_INTEGRATION:' + str(self.status))
        identity = self.last_receipt.identity
        snapshot = self.port.capture(scene_revision=revision, request_id='packing-bag-end',
                                     expected_epoch=str(identity.epoch),
                                     expected_revision=identity.map_revision,
                                     deadline=time.monotonic() + 120.)
        return snapshot, dict(integrated_frames=self.status['INTEGRATED'], receipts=dict(self.status),
                              refused_scans=sum(count == 0 for count in self.outputs.values()),
                              missing_frontend_status=seen['/livox/lidar'] - len(self.outputs),
                              emitted_slices=sum(self.outputs.values()),
                              slices_without_receipt=sum(self.outputs.values()) - self.status.total(),
                              published=dict(seen), last_stamp_ns=identity.last_integrated_stamp_ns)


def rebuild_snapshot(case, *, data_root, out):
    """Own only these two offline nodes. Never join the production ROS graph."""
    domain = int(os.environ.get('ROS_DOMAIN_ID', '-1'))
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not 100 <= domain <= 200:
        raise ValueError('DEDICATED_LOCAL_REPLAY_DOMAIN_REQUIRED')
    bag, profile = data_root / case['bag'], data_root / case['profile']
    actual = inventory(bag, profile)
    if actual != case['sha256']:
        raise ValueError('BAG_INPUT_DIGEST_MISMATCH')
    meta = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {row['topic_metadata']['name']: row['message_count'] for row in meta['topics_with_message_count']
              if row['topic_metadata']['name'] in TOPICS}
    if not all(counts.get(t, 0) > 0 for t in TOPICS):
        raise ValueError('BAG_TOPICS_REQUIRED')
    scene = yaml.safe_load((profile / 'scene_tf.yaml').read_text())
    files = [profile / 'self_mask.yaml', profile / 'observer.yaml']
    mask, owner = [yaml.safe_load(p.read_text())['/**']['ros__parameters'] for p in files]
    if not (mask['use_sim_time'] and owner['use_sim_time'] and mask['lidar_input_topic'] == '/livox/lidar'
            and not owner['cloud_topic'] and owner['input_mode'] == 'subscription'):
        raise ValueError('BAG_LIDAR_PROFILE_REQUIRED')
    config = ObserverConfiguration.load(owner['geometry_file'], owner['config_file'])
    inner = scene['container']['inner']
    if any(inner[key] != config.descriptor()[key] for key in ('floor_z', 'ceiling_z', 'length', 'width')):
        raise ValueError('BAG_HULL_MISMATCH')
    with ExitStack() as stack:
        stack.enter_context(_reserve_domain(domain))
        rclpy.init(args=[])
        stack.callback(rclpy.shutdown)
        trace = stack.enter_context((out / 'receipts.jsonl').open('x', buffering=1))
        frontend = stack.enter_context((out / 'frontend.log').open('x', buffering=1))
        player = BagPlayer(config, trace, frontend)
        stack.callback(player.destroy_node)
        discovery = time.monotonic() + 1.
        while time.monotonic() < discovery:
            rclpy.spin_once(player, timeout_sec=.05)
        if player.get_node_names() != [player.get_name()]:
            raise RuntimeError('BAG_DOMAIN_ALREADY_IN_USE')
        children = [stack.enter_context(_process(package, exe, params, out)) for package, exe, params in (
            ('luggage_perception', 'observer_self_mask_node', files[0]),
            ('uld_occ_observer', 'observer_node', files[1]))]
        snapshot, report = player.replay(bag, scene, children, counts,
                                         meta['starting_time']['nanoseconds_since_epoch'], actual['scene'])
    report.update(scene=dict(static_transforms=scene['static_transforms'], sha256=actual,
                             geometry_descriptor=config.descriptor()), domain=domain)
    return snapshot, report
