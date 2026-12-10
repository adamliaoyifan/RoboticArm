#!/usr/bin/env python3
"""Publish Livox PointCloud2 scans and IMU from a ROS 2 bag into FAST-LIO2.

Reads only /livox/lidar and /livox/imu (no joint states). Converts Livox
Mid-360 linear acceleration from g to m/s^2 by default, and converts each
PointCloud2 scan into livox_ros_driver2/msg/CustomMsg.

Requires sourcing the persistent FAST-LIO overlay (`third_party/fast_lio_ws/install`)
that provides `livox_ros_driver2` messages without polluting `elfin_humble_ws/src`.
"""
from __future__ import annotations

import argparse
import os
import struct
import sys
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "src" / "luggage_perception"))
from luggage_perception.eval.bag_mcap_source import iter_bag_messages  # noqa: E402

STANDARD_GRAVITY = 9.80665


def _custom_msg_from_cloud(cloud):
    step = int(cloud.point_step)
    count = int(cloud.width) * max(int(cloud.height), 1)
    raw = bytes(cloud.data)
    header_ns = (
        int(cloud.header.stamp.sec) * 1_000_000_000 + int(cloud.header.stamp.nanosec)
    )
    msg = CustomMsg()
    msg.header = cloud.header
    msg.header.frame_id = "livox_frame"
    msg.timebase = header_ns
    msg.lidar_id = 0
    msg.rsvd = [0, 0, 0]
    points = []
    for i in range(count):
        base = i * step
        x, y, z, intensity = struct.unpack_from("<ffff", raw, base)
        tag = raw[base + 16]
        line = raw[base + 17]
        timestamp = struct.unpack_from("<d", raw, base + 18)[0]
        if not (x == x and y == y and z == z and timestamp == timestamp):
            continue
        offset = int(timestamp) - header_ns
        if offset < 0 or offset > 200_000_000:
            continue
        point = CustomPoint()
        point.offset_time = offset
        point.x = float(x)
        point.y = float(y)
        point.z = float(z)
        point.reflectivity = int(min(255, max(0, intensity)))
        point.tag = int(tag)
        point.line = int(line) if line < 4 else 0
        points.append(point)
    msg.points = points
    msg.point_num = len(points)
    return msg, header_ns


class FastLioBagPlayer(Node):
    def __init__(self, bag_path: str, rate: float, accel_scale: float, settle_s: float):
        super().__init__("fastlio_bag_player")
        self.bag_path = bag_path
        self.rate = rate
        self.accel_scale = accel_scale
        self.settle_s = settle_s
        qos = QoSProfile(
            depth=2000,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.imu_pub = self.create_publisher(Imu, "/livox/imu", qos)
        self.lidar_pub = self.create_publisher(CustomMsg, "/livox/lidar_custom", qos)

    def _pace(self, stamp_ns: int, t0_ns: int, wall0: float) -> None:
        if self.rate <= 0.0:
            return
        target = wall0 + (stamp_ns - t0_ns) * 1e-9 / self.rate
        wait = target - time.monotonic()
        if wait > 0.0:
            time.sleep(wait)

    def _publish_imu(self, src: Imu) -> None:
        out = Imu()
        out.header = src.header
        out.header.frame_id = "livox_frame"
        out.orientation = src.orientation
        out.angular_velocity = src.angular_velocity
        out.linear_acceleration.x = src.linear_acceleration.x * self.accel_scale
        out.linear_acceleration.y = src.linear_acceleration.y * self.accel_scale
        out.linear_acceleration.z = src.linear_acceleration.z * self.accel_scale
        self.imu_pub.publish(out)

    def run(self) -> None:
        published_lidar = 0
        published_imu = 0
        t0 = None
        wall0 = time.monotonic()
        for rec in iter_bag_messages(self.bag_path, topics=["/livox/imu", "/livox/lidar"]):
            if rec.topic == "/livox/imu":
                if t0 is None:
                    t0 = rec.header_stamp_ns
                self._pace(rec.header_stamp_ns, t0, wall0)
                self._publish_imu(rec.message)
                published_imu += 1
            else:
                cloud, header_ns = _custom_msg_from_cloud(rec.message)
                if cloud.point_num < 100:
                    continue
                if t0 is None:
                    t0 = header_ns
                self._pace(header_ns, t0, wall0)
                self.lidar_pub.publish(cloud)
                published_lidar += 1
                if published_lidar % 100 == 0:
                    self.get_logger().info(
                        "lidar %d imu %d t=%.1fs"
                        % (published_lidar, published_imu, (header_ns - t0) * 1e-9)
                    )
            rclpy.spin_once(self, timeout_sec=0.0)
        self.get_logger().info("done lidar %d imu %d" % (published_lidar, published_imu))
        end = time.monotonic() + self.settle_s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, help="Path to ROS 2 MCAP bag directory.")
    parser.add_argument(
        "--rate",
        type=float,
        default=float(os.environ.get("FASTLIO_RATE", "0.5")),
        help="Playback rate multiplier (0 = as fast as possible).",
    )
    parser.add_argument(
        "--accel-scale",
        type=float,
        default=STANDARD_GRAVITY,
        help="Multiplier for /livox/imu linear_acceleration (9.80665 for g -> m/s^2).",
    )
    parser.add_argument(
        "--settle-s",
        type=float,
        default=10.0,
        help="Seconds to keep spinning after the final scan so FAST-LIO flushes.",
    )
    args = parser.parse_args()

    rclpy.init()
    node = FastLioBagPlayer(args.bag, args.rate, args.accel_scale, args.settle_s)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
