"""ROS boundary for standard stationary, self-masked physical point streams.

The common upstream publishers own settling and full-model self masking. This
adapter keeps their frames/stamps/labels, resolves exact-stamp TF and calls the
sole Store writer. It never subscribes to a sensor's raw stream by default.
"""
import json
import time
import numpy as np

from luggage_perception.physical_depth_input import PhysicalRangePolicy, prepare_physical_depth
from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind, UpdateStatus


def declare_physical_inputs(node):
    """Explicit opt-in; optical sources additionally require depth bounds."""
    config = dict(physical_ray_policy='measured_endpoint_native_dda',
                  lidar_filter_policy='finite_nonzero_xyz')
    for modality in ('optical', 'lidar'):
        for field in ('topic', 'frame'):
            name = 'physical_%s_%s' % (modality, field)
            config[name] = str(node.declare_parameter(name, '').value)
    for field in ('min', 'max'):
        name = 'physical_range_%s_m' % field
        config[name] = float(node.declare_parameter(name, 0.).value)
    enabled = [m for m in ('optical', 'lidar') if config['physical_%s_topic' % m]]
    if enabled:
        if 'optical' in enabled:
            PhysicalRangePolicy(config['physical_range_min_m'], config['physical_range_max_m'])
        for modality in enabled:
            if not config['physical_%s_frame' % modality]:
                raise ValueError('PHYSICAL_SOURCE_FRAME_REQUIRED')
        if len(enabled) == 2 and config['physical_optical_topic'] == config['physical_lidar_topic']:
            raise ValueError('PHYSICAL_MODALITIES_REQUIRE_DISTINCT_TOPICS')
    return config


def decode_physical_cloud(message):
    """Strict organized/padded PointCloud2 decoder; no partial-cloud fallback."""
    from sensor_msgs.msg import PointField
    fields = {}
    for field in message.fields:
        if field.name in fields:
            raise ValueError('PHYSICAL_DUPLICATE_FIELD')
        fields[field.name] = field
    width, height = int(message.width), int(message.height)
    step, row = int(message.point_step), int(message.row_step)
    if (step <= 0 or height <= 0 or row < width*step
            or len(message.data) < row*height):
        raise ValueError('PHYSICAL_CLOUD_LAYOUT_INVALID')
    endian = '>' if message.is_bigendian else '<'
    arrays = []
    for name in ('x', 'y', 'z'):
        field = fields.get(name)
        if (field is None or field.datatype != PointField.FLOAT32 or field.count != 1
                or field.offset+4 > step):
            raise ValueError('PHYSICAL_XYZ_LAYOUT_INVALID')
        arrays.append(np.ndarray((height, width), dtype=endian+'f4',
            buffer=message.data, offset=field.offset, strides=(row, step)).reshape(-1)
            if width else np.empty(0))
    labels = None
    field = fields.get('structure_terminal')
    if field is not None:
        if (field.datatype != PointField.UINT8 or field.count != 1 or field.offset >= step):
            raise ValueError('STRUCTURE_TERMINAL_LAYOUT_INVALID')
        labels = (np.ndarray((height, width), dtype='u1', buffer=message.data,
            offset=field.offset, strides=(row, step)).reshape(-1)
            if width else np.empty(0, dtype='u1'))
        if not np.isin(labels, (0, 1)).all():
            raise ValueError('STRUCTURE_TERMINALS_INVALID')
    return np.column_stack(arrays).astype(float), labels


class PhysicalDepthIngress:
    def __init__(self, node, store, config, *, target_frame, lookup_rt,
                 publish_snapshot, callback_group=None, authorize=None):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import String
        self.node, self.store, self.config = node, store, dict(config)
        self.target_frame, self.lookup_rt = target_frame, lookup_rt
        self.publish_snapshot, self.authorize = publish_snapshot, authorize
        self.subscriptions = []
        self.status = node.create_publisher(String, '/cargo_map/physical_input_status', 10)
        for label, modality in (('optical', 'rgbd'), ('lidar', 'lidar')):
            topic = config['physical_%s_topic' % label]
            if not topic:
                continue
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.subscriptions.append(node.create_subscription(PointCloud2, topic,
                lambda message, m=modality: self.receive(message, m), qos,
                callback_group=callback_group))

    def receive(self, message, modality):
        from std_msgs.msg import String
        started = time.monotonic()
        identity = self.store.snapshot().identity
        stamp = int(message.header.stamp.sec)*10**9 + int(message.header.stamp.nanosec)
        record = dict(modality=modality, stamp_ns=stamp,
                      source_frame=message.header.frame_id, epoch=identity.epoch,
                      revision=identity.revision, target_frame=self.target_frame)
        try:
            label = 'optical' if modality == 'rgbd' else 'lidar'
            if stamp <= 0 or message.header.frame_id != self.config['physical_%s_frame' % label]:
                raise ValueError('PHYSICAL_ACQUISITION_IDENTITY_INVALID')
            if self.authorize is not None:
                self.authorize()
            points, terminals = decode_physical_cloud(message)
            rt = self.lookup_rt(self.target_frame, message.header.frame_id, message.header.stamp)
            if rt is None:
                raise ValueError('PHYSICAL_ACQUISITION_TF_MISSING')
            rotation, origin = rt
            policy = (PhysicalRangePolicy(self.config['physical_range_min_m'],
                      self.config['physical_range_max_m']) if modality == 'rgbd' else None)
            points, terminals, counts = prepare_physical_depth(points, origin, rotation,
                                                              modality, policy, terminals)
            record['input_counts'] = counts
            result = self.store.apply_update(MapUpdate(
                operation_id='physical:%s:%s:%s:%d' %
                    (identity.epoch, modality, message.header.frame_id, stamp),
                kind=UpdateKind.INTEGRATE_DEPTH_VIEW, expected_snapshot=identity,
                geometry_hash=self.store.mapper.geometry_hash, points=points,
                origin=tuple(float(v) for v in origin),
                stamp_key=(modality, message.header.frame_id, stamp),
                acquisition_stamp_ns=stamp, settled=True, schema_version=1,
                sensor_modality=modality, sensor_frame=message.header.frame_id,
                structure_terminal=terminals))
            record.update(status=result.status.value, reason=result.reason,
                          revision=result.identity.revision, details=result.details)
            if result.accepted:
                self.publish_snapshot(result.snapshot)
        except ValueError as error:
            record.update(status=UpdateStatus.REJECTED.value, reason=str(error))
        finally:
            record['elapsed_s'] = time.monotonic()-started
            # Result details may contain dataclass identities on a replay.
            self.status.publish(String(data=json.dumps(record, default=str, sort_keys=True)))
        return record
