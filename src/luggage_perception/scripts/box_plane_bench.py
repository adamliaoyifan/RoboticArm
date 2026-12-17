#!/usr/bin/env python3
"""Read-only acquisition probe and offline box plane benchmark."""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import sys
import time
import uuid

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))

from luggage_perception.eval import box_plane_bench as bench


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def xyz(point):
    return [point.x, point.y, point.z]


def decode(kind, msg):
    if kind in ('trace', 'join_trace', 'stats', 'validity'):
        data = json.loads(msg.data)
        return data if kind == 'trace' else dict(data=data)
    if kind == 'O':
        return dict(stamp_ns=msg.input_stamp_ns, sensor_id=msg.sensor_id,
                    status=msg.status, accepted_points=msg.accepted_points,
                    hit_keys=msg.hit_keys, free_keys=msg.free_keys,
                    epoch=msg.identity.epoch, geometry_hash=msg.identity.geometry_hash,
                    config_digest=msg.identity.config_digest, queue_ms=msg.queue_ms,
                    fusion_ms=msg.fusion_ms)
    row = dict(stamp_ns=stamp_ns(msg.header), generation=msg.generation,
               instance_id=msg.instance_id, frame_id=msg.header.frame_id)
    if kind == 'YOLO':
        row.update(count=len(msg.detections))
    elif kind == 'G':
        geometry = xyz(msg.center) + xyz(msg.normal) + [msg.width, msg.depth, msg.yaw, msg.confidence]
        finite = all(map(math.isfinite, geometry))
        row.update(valid=msg.valid and finite, reason=msg.reason if finite else 'nonfinite',
                   geometry=geometry if finite else None, optical_frame=msg.yolo_optical_frame)
    elif kind == 'D':
        row.update(valid=msg.pca_valid and msg.box.top_surface_valid,
                   box_stamp_ns=stamp_ns(msg.box.header), reason=msg.pca_reason,
                   optical_frame=msg.yolo_optical_frame, candidates=len(msg.box.suction_candidates))
    else:
        row.update(valid=msg.valid, reason=msg.reason, domain_sha256=msg.domain_sha256)
    return row


def watch(args, manifest):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import String
    from luggage_msgs import msg
    from uld_occ_observer.msg import UpdateReceipt

    topics = {
        'trace': ('/luggage_detector/plane_trace', String),
        'stats': ('/luggage_detector/stream_stats_json', String),
        'join_trace': ('/semantic_point_filter/join_trace', String),
        'YOLO': ('/luggage/semantic/yolo_detections', msg.YoloDetections),
        'D': ('/luggage/perception/detection_frame', msg.DetectionFrame),
        'V': ('/luggage/suction_top_domain_v2', msg.SuctionTopDomainV2),
        'O': ('/uld_occ_observer/receipts', UpdateReceipt),
        'validity': ('/uld_occ_observer/validity', String),
    }
    if hasattr(msg, 'BoxTopEstimate'):
        topics['G'] = ('/luggage/perception/box_top', msg.BoxTopEstimate)
    manifest['topics'] = {k: v[0] for k, v in topics.items()}
    rows = []
    rclpy.init(args=[])
    node = rclpy.create_node('box_plane_bench', enable_rosout=False)

    def receive(kind, message):
        arrival = time.monotonic_ns()
        ros = node.get_clock().now().nanoseconds
        row = decode(kind, message)
        row.update(kind=kind, session=manifest['session'], arrival_ns=arrival, ros_ns=ros)
        rows.append(row)

    try:
        for kind, (name, datatype) in topics.items():
            qos = qos_profile_sensor_data
            if kind == 'validity':
                qos = QoSProfile(depth=64, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(datatype, name, lambda m, k=kind: receive(k, m), qos)
        start = time.monotonic_ns() + round(args.warmup * 1e9)
        manifest['start_ns'] = start
        deadline = start + round((args.seconds + 2) * 1e9)
        while time.monotonic_ns() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        manifest['publishers'] = {k: node.count_publishers(v[0]) for k, v in topics.items()}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return rows, bench.summarize(rows, start, args.seconds)


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT, text=True).strip()


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode', required=True)
    offline = modes.add_parser('replay')
    offline.add_argument('--input', type=Path, required=True)
    live = modes.add_parser('watch')
    live.add_argument('--warmup', type=float, default=15)
    live.add_argument('--seconds', type=float, default=30)
    for mode in (offline, live):
        mode.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.mode == 'watch' and not (args.seconds > 0 and args.warmup >= 0):
        parser.error('seconds must be positive and warmup nonnegative')
    manifest = dict(session=uuid.uuid4().hex, command=sys.argv, host=platform.node(),
                    system=platform.platform(), revision=git('rev-parse', 'HEAD'),
                    dirty=git('status', '--porcelain'), python=sys.version,
                    env={k: os.getenv(k) for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS',
                                                   'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION')},
                    sources={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                             for p in map(Path, (__file__, bench.__file__, bench.top.__file__))})
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    save(out / 'manifest.json', manifest)
    if args.mode == 'replay':
        sys.path.insert(0, str(PACKAGE / 'test'))
        import test_dynamic_top_surface
        manifest['inputs'] = bench.INPUTS
        rows, summary = bench.replay(args.input, test_dynamic_top_surface)
    else:
        rows, summary = watch(args, manifest)
    save(out / 'manifest.json', manifest)
    with (out / 'frames.jsonl').open('w') as frames:
        for row in rows:
            print(json.dumps(row, allow_nan=False), file=frames)
    with (out / 'timings.csv').open('w') as timings:
        fields = ['kind', 'stamp_ns', 'index', 'seed', 'yaw_deg', 'arrival_ns', 'event']
        fields += sorted({k for r in rows for k in r if k.endswith('_ms')})
        writer = csv.DictWriter(timings, fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)
    save(out / 'summary.json', summary)
    print(out / 'summary.json')


if __name__ == '__main__':
    main()
