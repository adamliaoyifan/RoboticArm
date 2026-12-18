#!/usr/bin/env python3
"""Simulate Livox Mid-360 non-repetitive scanning from Gazebo dense gpu_lidar.

Launch-owned single-stream adapter: subscribes to the bridged dense Fortress
gpu_lidar cloud (/livox/sim_raw_points) and publishes a non-repetitive,
Mid-360-rate (~18.4k pts/frame @ 10 Hz) PointCloud2 onto /livox/lidar.
Truncated or malformed payloads are dropped (fail closed).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2

from luggage_sim_runtime.mid360_scan_pattern import Mid360ScanPatternSampler


class Mid360ScanPatternNode(Node):
    def __init__(self):
        super().__init__("mid360_scan_pattern")
        self.declare_parameter("input_topic", "/livox/sim_raw_points")
        self.declare_parameter("output_topic", "/livox/lidar")
        self.declare_parameter("cycle_frames", 5)
        self.declare_parameter("seed", 360)

        cycle_frames = int(self.get_parameter("cycle_frames").value)
        seed = int(self.get_parameter("seed").value)
        self._sampler = Mid360ScanPatternSampler(
            cycle_frames=cycle_frames, seed=seed
        )
        self._drop_counts = {}

        pub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._pub = self.create_publisher(
            PointCloud2,
            str(self.get_parameter("output_topic").value),
            pub_qos,
        )
        self.create_subscription(
            PointCloud2,
            str(self.get_parameter("input_topic").value),
            self._on_cloud,
            qos_profile_sensor_data,
        )

    def _on_cloud(self, msg: PointCloud2) -> None:
        sampled, out_width, reason = self._sampler.sample_frame(
            int(msg.width),
            int(msg.height),
            int(msg.point_step),
            int(msg.row_step),
            msg.data,
        )
        if reason is not None:
            self._drop_counts[reason] = self._drop_counts.get(reason, 0) + 1
            return

        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = out_width
        out.fields = list(msg.fields)
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = out_width * msg.point_step
        out.is_dense = False
        out.data = sampled
        self._pub.publish(out)


def main():
    rclpy.init()
    node = Mid360ScanPatternNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
