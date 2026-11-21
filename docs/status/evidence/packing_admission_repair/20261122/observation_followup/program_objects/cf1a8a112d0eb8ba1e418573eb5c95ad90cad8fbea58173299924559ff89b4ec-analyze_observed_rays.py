#!/usr/bin/env python3
"""Read measured clouds/receipts and diagnose geometry before one snapshot.

No map updates, native integrations, admission calls or simulation queries.
Analytic intersections are diagnostic, never permission to clear map cells.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import sqlite3
import time

import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from uld_occ_observer.msg import UpdateReceipt
import yaml

from luggage_description.container_geometry import normalize_descriptor
from luggage_packing.placement_geometry import rotation
from luggage_planning.joint_operation.admission_replay import read_object


def intervals(origin, endpoints, normals, limits, *, max_parameter=1.):
    """Strict positive-length intersection of a segment with a convex interior.

    Planes use normals @ point <= limits. Tangency and endpoint-only touches
    are excluded. This is continuous geometry, not the native OctoMap DDA.
    """
    directions = endpoints-origin
    lower = np.zeros(len(endpoints))
    upper = np.full(len(endpoints),max_parameter)
    valid = np.any(directions != 0, axis=1)
    for normal, limit in zip(normals, limits):
        gap = limit-float(normal@origin)
        speed = directions@normal
        parallel = speed == 0
        valid &= ~(parallel & (gap <= 0))
        crossing = np.divide(gap, speed, out=np.zeros_like(speed), where=~parallel)
        lower = np.maximum(lower, np.where(speed < 0, crossing, -np.inf))
        upper = np.minimum(upper, np.where(speed > 0, crossing, np.inf))
    return valid & (lower < upper) & (upper > 0) & (lower < max_parameter), lower, upper


def controls():
    normals = np.vstack((np.eye(3), -np.eye(3)))
    ends = np.array([[2.,0,0], [-1.1,0,0], [-1.,0,0]])
    actual, _, _ = intervals(np.array([-2.,0,0]), ends, normals, np.ones(6))
    assert actual.tolist() == [True, False, False]
    tangent, _, _ = intervals(np.array([-2.,1,0]), np.array([[2.,1,0]]), normals, np.ones(6))
    assert not tangent[0]
    zero, _, _ = intervals(np.zeros(3), np.zeros((1,3)), normals, np.ones(6))
    assert not zero[0]
    shifted, _, _ = intervals(np.array([8.,10,10]), np.array([[12.,10,10]]),
                              normals, np.ones(6)+normals@np.array([10.,10,10]))
    assert shifted[0]
    direction,entry,_=intervals(np.array([-2.,0,0]),np.array([[-1.5,0,0]]),
                               normals,np.ones(6),max_parameter=np.inf)
    assert direction[0] and entry[0]==2.
    return dict(status='pass', scope='seven analytic segment/direction controls; not native ray integration')


def identity(receipt):
    value = receipt.identity
    return dict(epoch=str(value.epoch), geometry_hash=value.geometry_hash,
                config_digest=value.config_digest, clock_domain=value.clock_domain,
                map_revision=value.map_revision, observed_revision=value.observed_revision,
                last_integrated_stamp_ns=value.last_integrated_stamp_ns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag-dir', type=Path, required=True)
    parser.add_argument('--store', type=Path, required=True)
    parser.add_argument('--snapshot', required=True)
    parser.add_argument('--observer-config', type=Path, required=True)
    parser.add_argument('--release-blockers', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=False, parents=True)
    (args.output/'analytic_controls.json').write_text(json.dumps(controls(), indent=2)+'\n')
    started = time.monotonic()
    snapshot = read_object(args.store, args.snapshot)
    source = snapshot['map_source']
    config = yaml.safe_load(args.observer_config.read_text())
    blocker = json.loads(args.release_blockers.read_text())
    assert blocker['snapshot'] == args.snapshot
    hull = normalize_descriptor(snapshot['surface']['geometry_descriptor'])
    normals = [*np.eye(3), *-np.eye(3)]
    limits = [hull.half_x, hull.half_y, hull.ceiling_z,
              hull.half_x, hull.half_y, -hull.floor_z]
    if hull.chamfer is not None:
        chamfer = hull.chamfer
        slope = (chamfer.wall_y-chamfer.floor_y)/(chamfer.wall_z-hull.floor_z)
        normals.append(np.array([0., 1., -slope]))
        limits.append(chamfer.floor_y-slope*hull.floor_z)
    normals, limits = np.asarray(normals), np.asarray(limits)
    axes = np.asarray(blocker['release_axes_container'])
    center = np.asarray(blocker['release_centre_container'])
    box_normals = np.vstack((axes.T, -axes.T))
    box_limits = np.tile(np.asarray(blocker['conservative_dimensions_wdh'])/2, 2)+box_normals@center

    buffer = Buffer(cache_time=Duration(seconds=1000))
    tf_seen, receipt_seen, receipt_rows, clouds = set(), set(), [], []
    for path in sorted(args.bag_dir.glob('*.db3')):
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True) as connection:
            topics = {tid:(name, kind) for tid, name, kind in connection.execute('select id,name,type from topics')}
            for tid, (name, kind) in topics.items():
                if name not in ('/tf', '/tf_static', '/uld_occ_observer/receipts',
                                '/luggage/observation/optical_points', '/luggage/observation/lidar_points'):
                    continue
                for row, stamp, raw in connection.execute('select id,timestamp,data from messages where topic_id=? order by timestamp', (tid,)):
                    if name in ('/tf', '/tf_static'):
                        digest = hashlib.sha256(raw).hexdigest()
                        if digest in tf_seen:
                            continue
                        tf_seen.add(digest)
                        for transform in deserialize_message(raw, TFMessage).transforms:
                            if name == '/tf_static':
                                buffer.set_transform_static(transform, 'retained-measured-tf')
                            else:
                                buffer.set_transform(transform, 'retained-measured-tf')
                    elif name == '/uld_occ_observer/receipts':
                        digest = hashlib.sha256(raw).hexdigest()
                        if digest in receipt_seen:
                            continue
                        receipt_seen.add(digest)
                        receipt = deserialize_message(raw, UpdateReceipt)
                        record = dict(sensor=receipt.sensor_id, stamp_ns=receipt.input_stamp_ns,
                            status=receipt.status, identity=identity(receipt), cdr_sha256=digest,
                            bag=str(path), message_row=row,
                            **{key:int(getattr(receipt,key)) for key in
                               ('raw_points','accepted_points','free_keys','hit_keys','changed_keys')})
                        same = all(str(record['identity'][key]) == str(source[key]) for key in
                                   ('epoch','geometry_hash','config_digest','clock_domain'))
                        record['before_snapshot'] = (same and receipt.status == 'INTEGRATED'
                            and receipt.identity.map_revision <= source['map_revision']
                            and receipt.identity.observed_revision <= source['observed_revision']
                            and receipt.input_stamp_ns <= source['last_integrated_stamp_ns'])
                        receipt_rows.append(record)
                    else:
                        clouds.append((path, row, stamp, name))
    with (args.output/'receipts.jsonl').open('w') as stream:
        for row in receipt_rows:
            stream.write(json.dumps(row)+'\n')
    receipt_by_stamp = defaultdict(list)
    for row in receipt_rows:
        if row['status'] == 'INTEGRATED':
            receipt_by_stamp[row['sensor'], row['stamp_ns']].append(row)
    world_axes = rotation(snapshot['world_from_container']['quaternion_xyzw'])
    world_origin = np.asarray(snapshot['world_from_container']['translation'])
    cloud_seen, totals, examples = set(), defaultdict(Counter), []
    matched_receipts = set()
    with (args.output/'clouds.jsonl').open('w') as stream:
        for path, message_row, bagstamp, topic in clouds:
            if time.monotonic()-started > 540:
                raise TimeoutError('STATIC_ANALYSIS_DEADLINE')
            with sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True) as connection:
                raw = connection.execute('select data from messages where id=?', (message_row,)).fetchone()[0]
            digest = hashlib.sha256(raw).hexdigest()
            if digest in cloud_seen:
                continue
            cloud_seen.add(digest)
            message = deserialize_message(raw, PointCloud2)
            stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            sensor = 'livox' if 'lidar' in topic else 'd555'
            receipts = receipt_by_stamp.get((sensor, stamp), [])
            pre = [row for row in receipts if row['before_snapshot']]
            if len(receipts) > 1:
                raise ValueError('AMBIGUOUS_INTEGRATED_RECEIPT_IDENTITY')
            record = dict(sensor=sensor, stamp_ns=stamp, bag_stamp_ns=bagstamp,
                bag=str(path), message_row=message_row, cloud_sha256=digest,
                frame=message.header.frame_id, before_snapshot=bool(pre),
                receipt=receipts[0] if receipts else None)
            # Keep future observations separate; they cannot explain this snapshot.
            if not receipts:
                record['status'] = 'NO_RETAINED_INTEGRATED_RECEIPT'
                stream.write(json.dumps(record)+'\n')
                continue
            matched_receipts.add(receipts[0]['cdr_sha256'])
            cohort = sensor+('/before' if pre else '/after_or_other_identity')
            counts = totals[cohort]
            counts['clouds'] += 1
            try:
                transform = buffer.lookup_transform('world', message.header.frame_id, Time(nanoseconds=stamp))
            except TransformException as error:
                record.update(status='MISSING_TF', error=str(error))
                counts['missing_tf'] += 1
                stream.write(json.dumps(record)+'\n')
                continue
            q, t = transform.transform.rotation, transform.transform.translation
            sensor_axes = rotation((q.x,q.y,q.z,q.w))
            sensor_origin = np.array([t.x,t.y,t.z])
            origin = (sensor_origin-world_origin)@world_axes
            cloud = point_cloud2.read_points(message, field_names=['x','y','z'], skip_nans=False)
            points = np.column_stack([cloud[name] for name in ('x','y','z')]).astype(float)
            valid = np.isfinite(points).all(axis=1)
            if sensor == 'livox':
                valid &= np.any(points != 0, axis=1)
            else:
                valid &= (points[:,2] >= config['depth_z_min_m']) & (points[:,2] <= config['depth_z_max_m'])
            indices = np.flatnonzero(valid)
            accepted = points[valid]
            endpoints = (accepted@sensor_axes.T+sensor_origin-world_origin)@world_axes
            crosses_hull, _, _ = intervals(origin, endpoints, normals, limits)
            crosses_release, _, _ = intervals(origin, endpoints, box_normals, box_limits)
            inside = np.all(endpoints@normals.T <= limits, axis=1)
            parity = len(accepted) == receipts[0]['accepted_points']
            record.update(status='ANALYZED', raw_points=len(points), filtered_points=len(accepted),
                accepted_count_parity=parity, origin_container=origin.tolist(),
                hull_crossing_segments=int(crosses_hull.sum()), hull_inside_endpoints=int(inside.sum()),
                release_crossing_segments=int(crosses_release.sum()))
            for name in ('raw_points','filtered_points','hull_crossing_segments',
                         'hull_inside_endpoints','release_crossing_segments'):
                counts[name] += record[name]
            counts['accepted_count_mismatches'] += not parity
            counts['free_zero_frames'] += receipts[0]['free_keys'] == 0
            counts['hull_zero_frames'] += not np.any(crosses_hull)
            counts['free_zero_but_hull_crossing_frames'] += receipts[0]['free_keys'] == 0 and np.any(crosses_hull)
            if pre and sensor == 'd555' and len(examples) < 12:
                examples.append(record)
            stream.write(json.dumps(record)+'\n')
    receipt_totals = defaultdict(Counter)
    for row in receipt_rows:
        if row['status'] != 'INTEGRATED':
            continue
        label = row['sensor']+('/before' if row['before_snapshot'] else '/after_or_other_identity')
        receipt_totals[label]['frames'] += 1
        receipt_totals[label]['unmatched_cloud'] += row['cdr_sha256'] not in matched_receipts
        receipt_totals[label]['free_zero_frames'] += row['free_keys'] == 0
        for name in ('raw_points','accepted_points','free_keys','hit_keys','changed_keys'):
            receipt_totals[label][name] += row[name]
    summary = dict(scope='retained measured segments only; no native integration or map permission',
        snapshot=args.snapshot, source_identity=source,
        receipt_totals={key:dict(value) for key,value in receipt_totals.items()},
        measured_geometry={key:{name:int(count) for name,count in value.items()}
                           for key,value in totals.items()},
        cloud_records=len(cloud_seen), optical_before_examples=examples,
        native_integrations=0, admission_calls=0, elapsed_s=time.monotonic()-started)
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({key:value for key,value in summary.items() if key != 'optical_before_examples'}))


if __name__ == '__main__':
    main()
