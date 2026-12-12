"""
实机代码 (site / real-cell). Not part of the Gazebo simulation stack.
Replay helper: Restore selected compressed Orin or legacy site streams."""

from __future__ import annotations

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, PointCloud2

from .rgbd_codec import jpeg_to_color, png_to_depth

_SENSOR = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class D555DecompressNode(Node):
    def __init__(self) -> None:
        super().__init__("d555_decompress")
        self.declare_parameter("camera_namespace", "camera")
        self.declare_parameter("camera_name", "d555")
        ns = str(self.get_parameter("camera_namespace").value).strip("/")
        name = str(self.get_parameter("camera_name").value).strip("/")
        base = f"/{ns}/{name}"
        color = self.declare_parameter("color_transport", "jpeg").value
        depth = self.declare_parameter("depth_transport", "png").value
        lidar = self.declare_parameter("lidar_zstd", False).value
        self.reliable_zstd = self.declare_parameter("reliable_zstd", False).value
        self.inputs = []
        if color not in ("off", "jpeg") or depth not in ("off", "png", "zstd"):
            raise ValueError("unsupported site replay transport")
        if color == "jpeg":
            self._bridge(f"{base}/color/image_raw", "compressed", Image, jpeg_to_color)
        depth_topic = f"{base}/aligned_depth_to_color/image_raw"
        if depth == "png":
            self._bridge(depth_topic, "compressed", Image, png_to_depth)
        if depth == "zstd" or lidar:
            from .orin_zstd import decode_depth, decode_cloud
            if depth == "zstd":
                self._bridge(depth_topic, "zstd", Image, decode_depth)
            if lidar:
                self._bridge("/livox/lidar", "zstd", PointCloud2, decode_cloud)

    def _bridge(self, topic, suffix, message_type, decode):
        qos = QoSProfile(depth=20) if self.reliable_zstd and suffix == "zstd" else _SENSOR
        publisher = self.create_publisher(message_type, topic, qos)

        def restore(message):
            try:
                publisher.publish(decode(message))
            except Exception as exc:
                self.get_logger().error(f"{topic} decode failed: {exc}")

        source = f"{topic}/{suffix}"
        self.create_subscription(CompressedImage, source, restore, qos)
        self.inputs.append(source)

    def resume_when_ready(self):
        """A paused player cannot advance simulation time. Bound discovery by wall time."""
        from rosbag2_interfaces.srv import Resume
        client = self.create_client(Resume, "/rosbag2_player/resume")
        deadline = time.monotonic() + 10
        try:
            while time.monotonic() < deadline:
                missing = [name for name in self.inputs if self.count_publishers(name) == 0]
                if not missing and client.service_is_ready():
                    break
                rclpy.spin_once(self, timeout_sec=0.05)
            else:
                raise RuntimeError(f"replay discovery timed out, missing {missing}, "
                                   f"resume available={client.service_is_ready()}")
            future = client.call_async(Resume.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
            if not future.done() or future.result() is None:
                raise RuntimeError("rosbag2 player failed to resume")
            self.get_logger().info(f"Playback resumed with {self.inputs}")
        finally:
            self.destroy_client(client)


def main() -> None:
    rclpy.init()
    node = D555DecompressNode()
    try:
        if node.declare_parameter("resume_on_ready", False).value:
            node.resume_when_ready()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
