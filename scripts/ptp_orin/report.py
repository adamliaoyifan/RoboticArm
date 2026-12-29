"""Offline timing checks for native Orin MCAP recordings."""

import argparse
import csv
from collections import Counter
import json
from pathlib import Path

import numpy as np
import yaml
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from bagread import stamp
from host import host_check
from integrity import JOINTS, MAX_GAP_NS, check_ptp, points

TOPICS = {
    "/livox/lidar": "sensor_msgs/msg/PointCloud2",
    "/livox/imu": "sensor_msgs/msg/Imu",
    "/joint_states": "sensor_msgs/msg/JointState",
    "/clock_sync/d555": "std_msgs/msg/String",
    "/elfin/cps_telemetry": "std_msgs/msg/String",
}


def messages(bag):
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    files = meta["relative_file_paths"]
    if (meta["storage_identifier"] != "mcap" or not files or
            sorted(files) != sorted(p.name for p in bag.glob("*.mcap"))):
        raise ValueError("expected a complete native MCAP bag")
    expected = {}
    for row in meta["topics_with_message_count"]:
        info = row["topic_metadata"]
        topic = info["name"]
        if topic in TOPICS:
            if (topic in expected or info["type"] != TOPICS[topic]
                    or info["serialization_format"] != "cdr"):
                raise ValueError(f"unexpected metadata for {topic}")
            expected[topic] = row["message_count"]
    seen = Counter()
    types = {topic: get_message(name) for topic, name in TOPICS.items()}
    for name in files:
        with (bag / name).open("rb") as stream:
            reader = make_reader(stream, validate_crcs=True)
            for schema, channel, record in reader.iter_messages(topics=TOPICS, log_time_order=False):
                topic = channel.topic
                if schema is None or schema.name != TOPICS[topic] or channel.message_encoding != "cdr":
                    raise ValueError(f"unexpected schema for {topic}")
                seen[topic] += 1
                yield topic, record.log_time, deserialize_message(record.data, types[topic])
    if dict(seen) != {k: v for k, v in expected.items() if v}:
        raise ValueError("MCAP and metadata counts disagree")


def distribution_ms(ns):
    if not len(ns):
        return None
    values = np.percentile(np.asarray(ns, dtype=np.float64)/1e6, [0, 50, 95, 99, 100])
    return dict(zip(("min", "p50", "p95", "p99", "max"), values.tolist()))


def describe(rows, hz):
    stamps = np.array([t for t, _ in rows], dtype=np.int64)
    gaps = np.diff(stamps)
    return dict(n=len(rows), non_increasing=int((gaps <= 0).sum()),
                gaps_over_3_periods=int((gaps > 3e9/hz).sum()),
                gap_ms=distribution_ms(gaps),
                log_minus_header_ms=distribution_ms([log-t for t, log in rows]))


def joint_brackets(joints, spans):
    times = np.asarray(joints, dtype=np.int64)
    if not len(times) or (np.diff(times) <= 0).any():
        reason = "joint_order" if len(times) else "missing_joints"
        return [(reason, None)] * len(spans)
    results = []
    for first, last in spans:
        left = np.searchsorted(times, first, side="right") - 1
        right = np.searchsorted(times, last)
        if left < 0 or right == len(times):
            results.append(("unbracketed", None))
        else:
            gap = int(np.diff(times[left:right+1]).max(initial=0))
            results.append(("covered" if gap <= MAX_GAP_NS else "joint_gap", gap))
    return results


def device_check(folder, begin, end):
    if folder is None or not (folder / "ptp.csv").is_file():
        return {"state": "UNKNOWN", "reason": "no independent device trace"}
    try:
        offsets = check_ptp(folder, begin, end)
    except (ValueError, IndexError, KeyError, TypeError, OverflowError) as exc:
        return {"state": "REJECTED", "reason": str(exc)}
    return dict(state="WITHIN_U1_LIMITS", abs_offset_ns_p50_p95_max=offsets)


def pair_callbacks(path, lidar, spans):
    if path is None:
        return None, [None] * len(lidar)
    stamps = Counter(t for t, _ in lidar)
    start, end = min(stamps), max(b for _, b in spans)
    rollback = any(b < a for (a, _), (b, _) in zip(lidar, lidar[1:]))
    callbacks = {}
    epochs = set()
    previous = -1
    total = 0
    with path.open(newline="") as stream:
        reader = csv.reader(stream)
        if next(reader, []) != ["epoch", "header_ns", "callback_ns", "monotonic_ns"]:
            raise ValueError("unexpected callback CSV header")
        for row in reader:
            epoch, t, callback, mono = map(int, row)
            if epoch < 0 or mono <= previous or callback <= 0:
                raise ValueError("invalid callback sequence")
            previous = mono
            total += 1
            if start <= t <= end:
                epochs.add(epoch)
            if t in stamps:
                callbacks[t] = callback if t not in callbacks else None
    matched = [callbacks.get(t) if stamps[t] == 1 and len(epochs) == 1 and not rollback else None
               for t, _ in lidar]
    log_delta, tail_delta = [], []
    for when, (_, log), (_, tail) in zip(matched, lidar, spans):
        if when is not None:
            log_delta.append(when-log)
            tail_delta.append(when-tail)
    return dict(n=total, paired=len(log_delta), epochs=sorted(epochs), bag_rollback=rollback,
                unpaired_scans=len(lidar)-len(log_delta),
                callback_minus_log_ms=distribution_ms(log_delta),
                callback_minus_last_point_ms=distribution_ms(tail_delta)), matched


def analyze(bag, hz, diagnostics=None, trace=None, arrivals=None):
    lidar, imu, joints, spans, inversions = [], [], [], [], []
    camera, telemetry = Counter(), Counter()
    for topic, log, msg in messages(bag):
        if topic == "/livox/lidar":
            t = points(msg, log)["timestamp"]
            lidar.append((stamp(msg), log))
            spans.append((int(t.min()), int(t.max())))
            inversions.append(int((t[1:] < t[:-1]).sum()))
        elif topic == "/livox/imu":
            imu.append((stamp(msg), log))
        elif topic == "/joint_states":
            if msg.name != JOINTS or len(msg.position) != 6 or not np.isfinite(msg.position).all():
                raise ValueError("expected six ordered S20 joints")
            joints.append((stamp(msg), log))
        elif topic == "/clock_sync/d555":
            data = json.loads(msg.data)
            camera[f"{data.get('epoch')}/{data.get('quality')}"] += 1
        elif topic == "/elfin/cps_telemetry":
            data = json.loads(msg.data)
            telemetry[f"{data.get('schema')}/{data.get('pose_stamp_source', 'unknown')}"] += 1
    if not spans:
        raise ValueError("missing native /livox/lidar")
    coverage = joint_brackets([t for t, _ in joints], spans)
    callbacks, received = pair_callbacks(arrivals, lidar, spans)
    first = min(a for a, _ in spans)
    last = max(b for _, b in spans)
    if trace is not None:
        with trace.open("x", newline="") as f:
            writer = csv.writer(f)
            columns = ["header_ns", "first_ns", "last_ns", "bag_log_ns",
                       "point_time_inversions", "joints", "max_joint_gap_ns"]
            writer.writerow(columns + (["callback_ns"] if arrivals else []))
            for i, ((header, log), (a, b), count, (status, gap)) in enumerate(
                    zip(lidar, spans, inversions, coverage)):
                row = [header, a, b, log, count, status, gap]
                writer.writerow(row + ([received[i]] if arrivals else []))
    return dict(bag=bag.name, first_ns=first, last_ns=last,
                lidar=describe(lidar, 10), imu=describe(imu, 200),
                joints=describe(joints, hz), joint_hz=hz,
                joint_coverage=Counter(reason for reason, _ in coverage),
                scan_span_ms=distribution_ms([b-a for a, b in spans]),
                scans_over_100ms=sum(b-a > 100_000_000 for a, b in spans),
                scans_over_120ms=sum(b-a > 120_000_000 for a, b in spans),
                lidar_gaps_over_150ms=sum(t-s > 150_000_000 for (s, _), (t, _) in zip(lidar, lidar[1:])),
                scans_with_point_time_inversions=sum(n > 0 for n in inversions),
                log_minus_last_point_ms=distribution_ms([log-b for (_, log), (_, b) in zip(lidar, spans)]),
                callbacks=callbacks, d555_epoch_quality=camera, cps_schema_stamp_source=telemetry,
                host_phc=host_check(diagnostics, first, last),
                lidar_ptp=device_check(diagnostics, first, last))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path)
    p.add_argument("--joint-hz", required=True, type=int, choices=(50, 100))
    p.add_argument("--diagnostics", type=Path, help="Require host.jsonl and independent U1 ptp.csv")
    p.add_argument("--trace", type=Path, help="New per-scan CSV")
    p.add_argument("--arrivals", type=Path, help="CSV from observe --arrivals")
    args = p.parse_args()
    result = analyze(args.bag, args.joint_hz, args.diagnostics, args.trace, args.arrivals)
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))
    if args.diagnostics is not None and (result["lidar_ptp"]["state"] != "WITHIN_U1_LIMITS"
                                         or result["host_phc"]["state"] != "WITHIN_HOST_LIMITS"):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
