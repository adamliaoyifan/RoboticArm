"""Extract real, stationary-admitted XYZ from a ROS 2 MCAP, without a ROS graph."""
from collections import Counter
import hashlib
import json
import time

import numpy as np
import yaml

TOPIC = '/luggage/observation/lidar_points'
RECEIPTS = '/uld_occ_observer/receipts'
SHAPE = (197, 149)
STEP = 0.01
ORIGIN = np.array([-.745, -.985])


def read_reference(folder):
    """Only the recorded ULD geometry and separate reference image enter here."""
    required = {'geometry.yaml', 'surface.npz', 'metadata.json', 'observer.yaml', 'scene.yaml'}
    for line in (folder / 'SHA256SUMS').read_text().splitlines():
        digest, name = line.split()
        if name in required:
            required.remove(name)
            if hashlib.sha256((folder / name).read_bytes()).hexdigest() != digest:
                raise ValueError('reference checksum mismatch ' + name)
    if required:
        raise ValueError(f'missing reference checksums {required}')
    geom = json.loads(yaml.safe_load((folder / 'geometry.yaml').read_bytes())['descriptor_json'])
    meta = json.loads((folder / 'metadata.json').read_text())
    image = np.load(folder / 'surface.npz')['height']
    expected = ('container_link', 1.49, 1.97, .53, 2.117)
    if tuple(geom[k] for k in ('frame_id', 'length', 'width', 'floor_z', 'ceiling_z')) != expected:
        raise ValueError('expected G10 geometry')
    if (meta['resolution_m'] != STEP or image.shape != SHAPE or
            geom['geometry_hash'] != meta['identity']['geometry_hash'] or
            meta['identity']['map_revision'] != 1948):
        raise ValueError('expected the separate G10 R1948 reference')
    return geom, meta, image


def crop(points, geom):
    # XYZ in container_link. Keep only measured endpoints above the sloped ULD floor.
    x, y, z = points.T
    c = geom['chamfer']
    if c['side'] != 'positive_y':
        raise ValueError('unsupported chamfer')
    slope = (c['wall_z'] - geom['floor_z']) / (c['wall_y'] - c['floor_y'])
    inside = ((x >= ORIGIN[0]) & (x < -ORIGIN[0]) &
              (y >= ORIGIN[1]) & (y < -ORIGIN[1]) &
              (z >= geom['floor_z'] + slope * np.maximum(0., y-c['floor_y'])) &
              (z < geom['ceiling_z']))
    result = points[inside]
    result[:, 2] -= geom['floor_z']
    return result


def cloud_xyz(msg):
    if msg.header.frame_id != 'livox_frame':
        raise ValueError('unexpected cloud frame ' + msg.header.frame_id)
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    if any(k not in offsets for k in 'xyz'):
        raise ValueError('expected float32 XYZ')
    dtype = np.dtype(dict(names=list('xyz'), offsets=[offsets[k] for k in 'xyz'],
                          formats=['>f4' if msg.is_bigendian else '<f4']*3, itemsize=msg.point_step))
    rows = np.ndarray((msg.height, msg.width), dtype, msg.data, strides=(msg.row_step, msg.point_step))
    xyz = np.stack([rows[k] for k in 'xyz'], axis=-1).reshape(-1, 3)
    return xyz[np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)]


def stamp(msg):
    return msg.sec*1_000_000_000 + msg.nanosec


def read_bag(bag, reference, output):
    import rosbag2_py as rb
    from rclpy.duration import Duration
    from rclpy.serialization import deserialize_message as decode
    from rclpy.time import Time
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage
    from tf2_py import BufferCore
    from uld_occ_observer.msg import UpdateReceipt

    geom, meta, _ = read_reference(reference)
    config = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topic_count = {row['topic_metadata']['name']: row['message_count']
                   for row in config['topics_with_message_count']}
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag), storage_id='mcap'), rb.ConverterOptions('', ''))
    reader.set_filter(rb.StorageFilter(topics=['/tf', '/tf_static', TOPIC, RECEIPTS]))
    tf = BufferCore(Duration(nanoseconds=config['duration']['nanoseconds']+10**10))
    scans, receipts, joint_stamps = {}, {}, []
    receipt_counts = Counter()
    start = time.perf_counter()
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == TOPIC:
            msg = decode(data, PointCloud2)
            t = stamp(msg.header.stamp)
            if t in scans:
                raise ValueError('duplicate cloud stamp')
            scans[t] = cloud_xyz(msg)
        elif topic == RECEIPTS:
            msg = decode(data, UpdateReceipt)
            if msg.sensor_id != 'livox':
                continue
            if msg.status == 'INTEGRATED':
                if msg.identity.geometry_hash != geom['geometry_hash']:
                    raise ValueError('bag and reference geometry mismatch')
            receipts[msg.input_stamp_ns] = (msg.status, msg.identity.map_revision)
            receipt_counts[msg.status] += 1
        else:
            edges = decode(data, TFMessage).transforms
            if topic == '/tf':
                # On this robot a TF sample is one complete six-joint timestamp.
                joints = [e for e in edges if e.child_frame_id in JOINTS]
                if not joints:
                    continue
                if ({e.child_frame_id for e in joints} != JOINTS or
                        len({stamp(e.header.stamp) for e in joints}) != 1):
                    raise ValueError('incomplete arm TF sample')
                joint_stamps.append(stamp(joints[0].header.stamp))
                for edge in joints:
                    tf.set_transform(edge, 'bag')
            else:
                for edge in edges:
                    tf.set_transform_static(edge, 'bag')
    read_s = time.perf_counter() - start
    if not scans or len(scans) != topic_count[TOPIC] or not receipt_counts['INTEGRATED']:
        raise ValueError('missing observation or geometry evidence')
    times = np.unique(joint_stamps)
    traces, clouds, matrices, offsets = [], [], [], [0]
    with (output / 'trace.jsonl').open('w') as log:
        for t, sensor_xyz in sorted(scans.items()):
            t0 = time.perf_counter()
            j = int(np.searchsorted(times, t))
            i = j if j < len(times) and times[j] == t else j - 1
            status, revision = receipts.get(t, ('NO_RECEIPT', 0))
            row = dict(stamp_ns=t, input_points=len(sensor_xyz), receipt=status,
                       map_revision=revision or None, frame=None)
            if i < 0 or j >= len(times):
                row['status'] = 'NO_BRACKET'
            else:
                row.update(before_ns=int(times[i]), after_ns=int(times[j]))
                if times[j] - times[i] > 120_000_000:
                    row['status'] = 'TF_GAP'
                else:
                    pose = tf.lookup_transform_core('container_link', 'livox_frame',
                                                    Time(nanoseconds=t)).transform
                    p, q = pose.translation, pose.rotation
                    matrix = np.eye(4)
                    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                    matrix[:3, 3] = [p.x, p.y, p.z]
                    xyz = crop(sensor_xyz @ matrix[:3, :3].T + matrix[:3, 3], geom)
                    row.update(status='OK', frame=len(clouds), points=len(xyz))
                    clouds.append(xyz.astype('f'))
                    offsets.append(offsets[-1]+len(xyz))
                    matrices.append(matrix)
            row['tf_crop_ms'] = (time.perf_counter() - t0)*1000
            log.write(json.dumps(row)+'\n')
            traces.append(row)
    if not clouds or not offsets[-1]:
        raise ValueError('no measured points in the ULD')
    info = dict(bag=str(bag), read_s=read_s, input_topic=TOPIC, frames=len(scans),
                source_points=sum(map(len, scans.values())), cropped_points=offsets[-1],
                tf_samples=len(times), status=dict(Counter(row['status'] for row in traces)),
                receipts=dict(receipt_counts), matched=dict(Counter(row['receipt'] for row in traces
                                                                    if row['status']=='OK')),
                geometry_hash=geom['geometry_hash'], reference_saved_ns=meta['saved_ns'],
                first_ns=min(scans), last_ns=max(scans))
    (output / 'input.json').write_text(json.dumps(info, indent=2))
    np.savez(output / 'frames.npz', xyz=np.concatenate(clouds), offsets=offsets, transforms=matrices,
             stamps=[r['stamp_ns'] for r in traces if r['status']=='OK'],
             receipt=[r['receipt'] for r in traces if r['status']=='OK'])
    print(json.dumps(info, indent=2), flush=True)


JOINTS = {f'elfin_link{i}' for i in range(1, 7)}
