"""Generated PointCloud2/CDR into the actual G Store, no ROS graph needed."""
import copy
import json
import struct
from types import SimpleNamespace
import numpy as np
import pytest
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import PointCloud2, PointField

from luggage_perception.cargo_physical_ingress import (
    PhysicalDepthIngress, declare_physical_inputs, decode_physical_cloud)
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
from test_grid_depth_transaction import store, state, frozen
from luggage_perception.cargo_volume_mapper import FREE, OCCUPIED, UNKNOWN


def cloud(points, *, frame='optical', stamp=10**9, labels=None,
          big=False, width=None, row_padding=0, offsets=(8, 0, 4)):
    message = PointCloud2()
    message.header.frame_id = frame
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 10**9)
    message.width = len(points) if width is None else width
    message.height = len(points)//message.width if message.width else 1
    message.point_step = 16
    message.row_step = message.width*16 + row_padding
    message.is_bigendian = big
    message.fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                      for n, o in zip(('x', 'y', 'z'), offsets)]
    if labels is not None:
        message.fields.append(PointField(name='structure_terminal', offset=12,
            datatype=PointField.UINT8, count=1))
    data = bytearray(message.row_step*message.height)
    for i, point in enumerate(points):
        start = (i//message.width)*message.row_step + (i%message.width)*16
        for value, offset in zip(point, offsets):
            struct.pack_into(('>' if big else '<')+'f', data, start+offset, value)
        if labels is not None:
            data[start+12] = labels[i]
    message.data = bytes(data)
    return message


class Publisher:
    def __init__(self): self.messages = []
    def publish(self, message): self.messages.append(message)


class Host:
    def __init__(self, parameters=None):
        self.parameters = parameters or {}
        self.callbacks = {}
    def declare_parameter(self, name, default):
        return SimpleNamespace(value=self.parameters.get(name, default))
    def create_publisher(self, *args): return Publisher()
    def create_subscription(self, kind, topic, callback, qos, **kwargs):
        self.callbacks[topic] = callback
        return SimpleNamespace(topic=topic, depth=qos.depth)


def fixture():
    host = Host(dict(physical_optical_topic='masked-optical', physical_optical_frame='optical',
        physical_lidar_topic='masked-lidar', physical_lidar_frame='lidar',
        physical_range_min_m=.01, physical_range_max_m=2.))
    config = declare_physical_inputs(host)
    owner = store()
    calls, snapshots = [], []
    rotation = np.array([(0., 0., 1.), (0., 1., 0.), (-1., 0., 0.)])
    def lookup(target, source, stamp):
        calls.append((target, source, stamp.sec, stamp.nanosec))
        return rotation, (-.3, 0., .1)
    ingress = PhysicalDepthIngress(host, owner, config, target_frame='container_link',
        lookup_rt=lookup, publish_snapshot=snapshots.append)
    return host, owner, ingress, calls, snapshots


@pytest.mark.parametrize('big', [False, True])
def test_real_cdr_padded_organized_reordered_xyz_and_aligned_labels(tmp_path, big):
    points = [(1., 2., 3.), (4., 5., 6.), (7., 8., 9.), (10., 11., 12.)]
    message = cloud(points, labels=(0, 1, 1, 0), width=2, row_padding=8, big=big)
    wire = serialize_message(message)
    (tmp_path/'organized.cdr').write_bytes(wire)
    actual, labels = decode_physical_cloud(deserialize_message(wire, PointCloud2))
    np.testing.assert_array_equal(actual, points)
    np.testing.assert_array_equal(labels, (0, 1, 1, 0))


@pytest.mark.parametrize('fault', ['truncated', 'duplicate', 'xyz', 'label-type', 'label-value'])
def test_malformed_wire_refuses_without_write(tmp_path, fault):
    _, owner, ingress, _, snapshots = fixture()
    message = cloud([(0., 0., .3)], labels=(0,), frame='lidar')
    if fault == 'truncated': message.data = bytes(message.data)[:-1]
    if fault == 'duplicate': message.fields.append(copy.deepcopy(message.fields[0]))
    if fault == 'xyz': message.fields[0].datatype = PointField.FLOAT64
    if fault == 'label-type': message.fields[-1].datatype = PointField.FLOAT32
    if fault == 'label-value':
        data = bytearray(message.data); data[12] = 2; message.data = bytes(data)
    (tmp_path/(fault+'.cdr')).write_bytes(serialize_message(message))
    before = frozen(owner)
    result = ingress.receive(message, 'lidar')
    assert result['status'] == 'rejected'
    assert frozen(owner) == before and not snapshots


def test_actual_callbacks_transform_origin_and_distinguish_simultaneous_sensors(tmp_path):
    host, owner, ingress, calls, snapshots = fixture()
    for n in range(5):
        message = cloud([(0., 0., .3)], stamp=10**9+n)
        (tmp_path/('rgbd-%d.cdr' % n)).write_bytes(serialize_message(message))
        host.callbacks['masked-optical'](message)
    assert state(owner, (.005, .005, .105)) == OCCUPIED
    assert state(owner, (-.075, .005, .105)) == FREE
    assert state(owner, (.075, .005, .105)) == UNKNOWN
    assert calls[-1] == ('container_link', 'optical', 1, 4)
    assert owner.snapshot().acquisition_stamp_ns == 10**9+4
    original = owner.snapshot().identity
    host.callbacks['masked-lidar'](cloud([(0., 0., .3)], frame='lidar', stamp=10**9+4))
    assert owner.snapshot().identity != original
    assert len(snapshots) == 6
    message = cloud([(0., 0., .3)], frame='lidar', stamp=10**9+4)
    before = frozen(owner)
    assert ingress.receive(message, 'lidar')['status'] == 'already_processed'
    assert frozen(owner) == before and len(snapshots) == 6


@pytest.mark.parametrize('fault', ['frame', 'stamp', 'tf', 'rotation', 'reset', 'empty'])
def test_acquisition_refusals_preserve_state(fault):
    _, owner, ingress, _, snapshots = fixture()
    message = cloud([(0., 0., .3)])
    if fault == 'frame': message.header.frame_id = 'other'
    if fault == 'stamp': message.header.stamp.sec = 0
    if fault == 'tf': ingress.lookup_rt = lambda *args: None
    if fault == 'rotation': ingress.lookup_rt = lambda *args: (-np.eye(3), (0., 0., 0.))
    if fault == 'reset':
        def reset(*args):
            owner.apply_update(MapUpdate('reset', UpdateKind.RESET))
            return np.eye(3), (0., 0., 0.)
        ingress.lookup_rt = reset
    if fault == 'empty': message = cloud([])
    before = frozen(owner)
    result = ingress.receive(message, 'rgbd')
    assert result['status'] == 'rejected'
    if fault == 'reset':
        assert result['reason'] == 'EPOCH_MISMATCH'
        assert bytes(owner.mapper._grid) == before[0]
        assert owner.snapshot().acquisition_stamp_ns == 0
    else:
        assert frozen(owner) == before
    assert not snapshots


def test_disabled_config_and_missing_range_are_explicit():
    host = Host()
    config = declare_physical_inputs(host)
    PhysicalDepthIngress(host, store(), config, target_frame='container_link',
        lookup_rt=lambda *args: None, publish_snapshot=lambda *args: None)
    assert not host.callbacks
    with pytest.raises(ValueError, match='RANGE_INVALID'):
        declare_physical_inputs(Host(dict(physical_optical_topic='points')))
    with pytest.raises(ValueError, match='SOURCE_FRAME_REQUIRED'):
        declare_physical_inputs(Host(dict(physical_optical_topic='points',
            physical_range_min_m=.1, physical_range_max_m=2.)))
    with pytest.raises(ValueError, match='DISTINCT_TOPICS'):
        declare_physical_inputs(Host(dict(physical_optical_topic='same',
            physical_lidar_topic='same', physical_optical_frame='optical',
            physical_lidar_frame='lidar', physical_range_min_m=.1, physical_range_max_m=2.)))


def test_calibrated_terminals_only_suppress_their_own_hit_and_are_fingerprinted():
    _, owner, ingress, _, _ = fixture()
    for n in range(5):
        result = ingress.receive(cloud([(0., -.035, .3), (0., .035, .3)],
            frame='lidar', stamp=10**9+n, labels=(1, 0)), 'lidar')
        assert result['status'] == 'accepted'
    assert state(owner, (.005, -.035, .105)) == UNKNOWN
    assert state(owner, (.005, .035, .105)) == OCCUPIED
    assert state(owner, (.075, -.035, .105)) == UNKNOWN
    assert state(owner, (-.075, -.035, .105)) == FREE
    before = frozen(owner)
    result = ingress.receive(cloud([(0., -.035, .3), (0., .035, .3)],
        frame='lidar', stamp=10**9+4, labels=(0, 0)), 'lidar')
    assert result['reason'] == 'OPERATION_ID_CONFLICT'
    assert before == frozen(owner)


def test_actual_mapper_node_wires_ingress_config_and_acquisition_tf(tmp_path):
    """Construct the real node and use its actual TF buffer, not a source-text gate."""
    import hashlib
    import importlib.util
    import os
    from pathlib import Path
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from ament_index_python.packages import get_package_prefix
    from luggage_perception.cargo_map_provenance import effective_configuration
    if os.environ.get('G_INGRESS_TEST_MODE') == 'installed':
        path = Path(get_package_prefix('luggage_perception'))/'lib/luggage_perception/cargo_volume_mapper_node.py'
    else:
        path = Path(__file__).resolve().parents[1]/'scripts/cargo_volume_mapper_node.py'
    spec = importlib.util.spec_from_file_location('physical_ingress_host_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init(domain_id=131, args=['--ros-args', '-p', 'resolution:=0.05',
        '-p', 'physical_optical_topic:=/component/masked_optical',
        '-p', 'physical_optical_frame:=optical',
        '-p', 'require_initial_declaration:=true',
        '-p', 'physical_range_min_m:=0.01', '-p', 'physical_range_max_m:=2.0'])
    node = None
    try:
        node = module.CargoVolumeMapperNode()
        from rclpy.parameter import Parameter
        changed = node.set_parameters([Parameter('require_initial_declaration',value=False)])
        assert not changed[0].successful
        ingress = node._physical_ingress
        assert len(ingress.subscriptions) == 1
        assert ingress.subscriptions[0].topic_name == '/component/masked_optical'
        effective = effective_configuration(node._mapper,
            require_confirmation=node._require_confirmed_map, validity_max_age_ns=10**9,
            require_initial_declaration=True,
            input_configuration=dict(integration_frame_id=node._frame,
                minimum_z_container=node._floor_z+node._min_z_above_floor,
                freshness_window_sec=node._freshness_window_sec,
                physical_inputs=ingress.config))
        assert node._store.lifecycle.record.config_digest == hashlib.sha256(effective).hexdigest()
        stamp = node.get_clock().now().nanoseconds
        transform = TransformStamped()
        transform.header.frame_id = 'container_link'
        transform.child_frame_id = 'optical'
        transform.header.stamp.sec, transform.header.stamp.nanosec = divmod(stamp, 10**9)
        transform.transform.translation.x = -1.
        transform.transform.translation.z = node._mapper.center[2]
        transform.transform.rotation.y = np.sqrt(.5)
        transform.transform.rotation.w = np.sqrt(.5)
        node._tf_buffer.set_transform(transform, 'component-test')
        message = cloud([(0., 0., 1.)], stamp=stamp)
        (tmp_path/'actual_node_input.cdr').write_bytes(serialize_message(message))
        (tmp_path/'actual_node_tf.cdr').write_bytes(serialize_message(transform))
        early = ingress.receive(message, 'rgbd')
        (tmp_path/'actual_node_early_result.json').write_text(json.dumps(early, default=str))
        assert early['status'] == 'rejected' and early['reason'] == 'WAIT_INITIAL_EMPTY_DECLARATION'
        assert not any(node._mapper._grid)
        from luggage_msgs.srv import InitializeCargoEmpty
        request = InitializeCargoEmpty.Request(initialization_id='node-initial',
            declared_by='component-test', producer='grid_g', expected_epoch=node._store.epoch,
            config_digest=node._store.lifecycle.record.config_digest,
            geometry_hash=node._mapper.geometry_hash)
        assert node._empty_service.service.srv_name == '/cargo_map/initialize_empty'
        (tmp_path/'actual_node_initialize_request.cdr').write_bytes(serialize_message(request))
        initialized = node._empty_service.initialize(request, InitializeCargoEmpty.Response())
        (tmp_path/'actual_node_initialize_response.cdr').write_bytes(serialize_message(initialized))
        assert initialized.accepted and initialized.initialization_stamp_ns > 0
        assert node._store.lifecycle.record.last_integrated_stamp_ns == 0
        result = ingress.receive(message, 'rgbd')
        (tmp_path/'actual_node_result.json').write_text(json.dumps(result, default=str))
        assert result['status'] == 'accepted', result
        assert node._store.snapshot().acquisition_stamp_ns == stamp
        assert node._store.lifecycle.record.state == 'VALID'
        assert node._store.apply_update(MapUpdate('node-reset',UpdateKind.RESET)).accepted
        stamp = node.get_clock().now().nanoseconds
        transform.header.stamp.sec, transform.header.stamp.nanosec = divmod(stamp,10**9)
        node._tf_buffer.set_transform(transform, 'component-test')
        message = cloud([(0.,0.,1.)], stamp=stamp)
        rebuilt = ingress.receive(message,'rgbd')
        (tmp_path/'actual_node_rebuild_result.json').write_text(json.dumps(rebuilt,default=str))
        assert rebuilt['status']=='accepted' and node._store.lifecycle.state=='VALID'
        assert node._store.snapshot().initialization_id==''
    finally:
        if node is not None:
            node.shutdown_tf()
            node.destroy_node()
        rclpy.shutdown()
