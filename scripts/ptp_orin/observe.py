"""Measure callback ages on one Orin without modifying any sensor topic."""

import argparse
from collections import Counter
from contextlib import ExitStack
import csv
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from std_msgs.msg import String

from luggage_perception.site_timing import TimingWindow, pair_counts


STREAMS = {
    "joints": (JointState, "/joint_states"),
    "imu": (Imu, "/livox/imu"),
    "lidar": (PointCloud2, "/livox/lidar"),
    "color": (Image, "/camera/d555/color/image_raw"),
    "depth": (Image, "/camera/d555/aligned_depth_to_color/image_raw"),
}


class Samples:
    def __init__(self, joint_hz):
        self.joint_hz = joint_hz
        self.epoch = 0
        self.faults = Counter()
        self.counts = Counter()
        self.windows = self.new_windows()
        self.mapping = None
        self.cps = None

    def new_windows(self):
        return {key: TimingWindow(key, joint_hz=self.joint_hz, epoch=self.epoch)
                for key in STREAMS}

    def reset(self, reason):
        self.faults[reason] += 1
        self.epoch += 1
        self.windows = self.new_windows()
        self.mapping = self.cps = None

    def add(self, key, stamp_ns, receive_ns, mono):
        previous = self.windows[key].previous
        if previous is not None and stamp_ns < previous:
            self.reset(f"{key}:rollback")
        if stamp_ns <= 0:
            self.faults[f"{key}:invalid_stamp"] += 1
            return
        self.windows[key].add(stamp_ns, receive_ns, mono)
        self.counts[key] += 1

    def metadata(self, key, message, mono):
        try:
            data = json.loads(message)
            if not isinstance(data, dict):
                raise ValueError
            if key == "camera":
                epoch, quality = data["epoch"], data["quality"]
                if type(epoch) is not int or epoch < 0 or not isinstance(quality, str):
                    raise ValueError
                if self.mapping and epoch != self.mapping[1]:
                    self.reset("camera:epoch")
                elif self.mapping and (quality == "locked") != (self.mapping[2] == "locked"):
                    self.reset("camera:lock_change")
                self.mapping = (mono, epoch, quality)
                if quality != "locked":
                    self.faults["camera:unlocked"] += 1
            else:
                if data.get("rate_hz_set", self.joint_hz) != self.joint_hz:
                    self.faults["cps:rate_mismatch"] += 1
                self.cps = (mono, dict(schema=data["schema"], rate_hz_set=data.get("rate_hz_set"),
                                       rate_hz_act=data.get("rate_hz_act"),
                                       pose_stamp_source=data.get("pose_stamp_source"),
                                       pose_rtt_ms=data.get("pose_rtt_ms")))
        except (KeyError, TypeError, ValueError):
            self.reset(f"{key}:invalid_metadata")

    def summary(self, now):
        streams = {key: window.summary(now) for key, window in self.windows.items()}
        for key, window in self.windows.items():
            streams[key]["latched"] = sorted(window.latched)
        return dict(epoch=self.epoch, joint_hz=self.joint_hz, streams=streams,
                    faults=dict(self.faults), total=dict(self.counts),
                    pairs=pair_counts(self.windows["color"], self.windows["depth"], now),
                    d555=None if not self.mapping or now-self.mapping[0] > .5 else
                    dict(epoch=self.mapping[1], quality=self.mapping[2]),
                    cps=None if not self.cps or now-self.cps[0] > .5 else self.cps[1],
                    lidar_ptp="UNKNOWN")


class OrinObserver(Node):
    def __init__(self, hz, arrivals=None):
        super().__init__("orin_clock_observer", enable_rosout=False,
                         start_parameter_services=False)
        if self.get_parameter("use_sim_time").value:
            raise ValueError("requires the physical host clock")
        self.samples = Samples(hz)
        self.arrivals = arrivals
        if arrivals is not None:
            arrivals.writerow(("epoch", "header_ns", "callback_ns", "monotonic_ns"))
        self.publishers_seen = {}
        for key, (kind, topic) in STREAMS.items():
            self.create_subscription(kind, topic, self.receiver(key), qos_profile_sensor_data)
        for key, topic in (("camera", "/clock_sync/d555"), ("cps", "/elfin/cps_telemetry")):
            self.create_subscription(String, topic, self.meta_receiver(key), qos_profile_sensor_data)

    def receiver(self, key):
        def callback(msg):
            received, mono = time.time_ns(), time.monotonic_ns()
            t = msg.header.stamp
            stamp_ns = t.sec * 10**9 + t.nanosec
            self.samples.add(key, stamp_ns, received, mono / 1e9)
            if key == "lidar" and self.arrivals is not None:
                self.arrivals.writerow((self.samples.epoch, stamp_ns, received, mono))
        return callback

    def meta_receiver(self, key):
        def callback(msg):
            self.samples.metadata(key, msg.data, time.monotonic())
        return callback

    def snapshot(self):
        publishers = {}
        for key, (_, topic) in STREAMS.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            publishers[key] = sorted(bytes(e.endpoint_gid).hex() for e in endpoints)
            if key in self.publishers_seen and publishers[key] != self.publishers_seen[key]:
                self.samples.reset(f"{key}:publisher_change")
            self.publishers_seen[key] = publishers[key]
        result = self.samples.summary(time.monotonic())
        return dict(result, publishers=publishers, stamp_ns=time.time_ns(),
                    monotonic_ns=time.monotonic_ns(),
                    non_unique_sources=[key for key, ids in publishers.items() if len(ids) != 1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--joint-hz", required=True, type=int, choices=(50, 100))
    parser.add_argument("--seconds", required=True, type=int)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--arrivals", type=Path, help="Record each LiDAR callback to a new CSV")
    args = parser.parse_args()
    if not 2 <= args.seconds <= 3600:
        parser.error("choose 2..3600 seconds")
    with ExitStack() as stack:
        out = stack.enter_context(args.out.open("x"))
        arrivals = None
        if args.arrivals:
            arrivals = csv.writer(stack.enter_context(args.arrivals.open("x", newline="")))
        rclpy.init(args=[])
        try:
            node = OrinObserver(args.joint_hz, arrivals)
            start = time.monotonic()
            for tick in range(1, args.seconds+1):
                while (remaining := start+tick-time.monotonic()) > 0:
                    rclpy.spin_once(node, timeout_sec=remaining)
                print(json.dumps(node.snapshot(), allow_nan=False), file=out, flush=True)
            node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
