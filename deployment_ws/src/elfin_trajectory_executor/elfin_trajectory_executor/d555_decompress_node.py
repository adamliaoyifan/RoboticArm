"""
实机代码 (site / real-cell). Not part of the Gazebo simulation stack.
Replay helper: Restore selected compressed Orin or legacy site streams."""

from __future__ import annotations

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
        publisher = self.create_publisher(message_type, topic, _SENSOR)

        def restore(message):
            try:
                publisher.publish(decode(message))
            except Exception as exc:
                self.get_logger().error(f"{topic} decode failed: {exc}")

        self.create_subscription(CompressedImage, f"{topic}/{suffix}", restore, _SENSOR)


def main() -> None:
    rclpy.init()
    node = D555DecompressNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
