#!/usr/bin/python3
"""Read-only MCAP cadence check. Stamp differences cannot prove PTP lock."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState, PointCloud2

TYPES = {"/livox/imu": Imu, "/joint_states": JointState, "/livox/lidar": PointCloud2}


def percentiles(values):
    return dict(zip(("p50", "p95", "p99", "max"),
                    np.percentile(values, [50, 95, 99, 100]).tolist()))


def scan_bounds(msg):
    fields = [f for f in msg.fields if f.name == "timestamp"]
    if (len(fields) != 1 or fields[0].datatype != 8 or fields[0].count != 1
            or fields[0].offset + 8 > msg.point_step or msg.is_bigendian
            or msg.row_step < msg.width * msg.point_step or not msg.width * msg.height):
        raise ValueError("expected native PointXYZRTLT with absolute ns timestamp")
    stamps = np.ndarray((msg.height, msg.width), dtype="<f8", buffer=msg.data,
                        offset=fields[0].offset, strides=(msg.row_step, msg.point_step))
    if not np.isfinite(stamps).all():
        raise ValueError("invalid point times")
    return int(stamps.min()), int(stamps.max())


def inspect(path):
    ts = {topic: [] for topic in TYPES}
    frames = {topic: Counter() for topic in TYPES}
    accel, gyro, spans = [], [], []
    with path.open("rb") as file:
        reader = make_reader(file, validate_crcs=True)
        for schema, channel, event in reader.iter_messages(topics=list(TYPES), log_time_order=False):
            topic = channel.topic
            cls = TYPES[topic]
            if schema.name != "sensor_msgs/msg/" + cls.__name__:
                raise ValueError(f"{path}: unsupported {topic} type {schema.name}")
            msg = deserialize_message(event.data, cls)
            t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if t <= 0:
                raise ValueError(f"{path}: invalid {topic} header stamp")
            ts[topic].append(t)
            frames[topic][msg.header.frame_id] += 1
            if cls is Imu:
                for data, v in [(accel, msg.linear_acceleration), (gyro, msg.angular_velocity)]:
                    data.append((v.x, v.y, v.z))
            elif cls is PointCloud2:
                lo, hi = scan_bounds(msg)
                if max(abs(lo-t), abs(hi-t)) > 200_000_000:
                    raise ValueError("point time domain or scan length requires review")
                spans.append((max(t, hi)-min(t, lo)) / 1e6)
    result = {"file": path.name, "ptp": "not_evaluated"}
    for topic, values in ts.items():
        if len(values) < 2:
            raise ValueError(f"{path}: insufficient {topic} messages")
        gaps = np.diff(np.asarray(values, dtype=np.int64)) / 1e6
        result[topic] = dict(count=len(values), frames=frames[topic],
                             non_increasing=int(np.sum(gaps <= 0)), gap_ms=percentiles(gaps))
        if topic in ("/livox/imu", "/joint_states"):
            limit = 20 if topic == "/livox/imu" else 50
            result[topic][f"gaps_over_{limit}ms"] = int(np.sum(gaps > limit))
    if not np.isfinite([accel, gyro]).all():
        raise ValueError("invalid IMU data")
    result["accel_norm_raw"] = percentiles(np.linalg.norm(accel, axis=1))
    result["gyro_norm_rad_s"] = percentiles(np.linalg.norm(gyro, axis=1))
    result["scan_span_ms"] = percentiles(spans)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    print(json.dumps([inspect(p) for p in parser.parse_args().bags], indent=2, allow_nan=False))
