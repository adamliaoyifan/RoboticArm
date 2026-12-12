"""Observe receipt of selected recording inputs over one monotonic time window."""
from contextlib import ExitStack
from dataclasses import dataclass
from functools import partial
from math import isfinite
from time import monotonic

from .record_profiles import parse_robot_fault
from .record_topics import BY_ID, TopicSpec


@dataclass(frozen=True)
class Reading:
    count: int
    hz: float | None
    bytes_per_second: float
    issue: str = ""


@dataclass(frozen=True)
class ProbeResult:
    readings: dict[str, Reading]
    error: str = ""


def _validate(topic_id, msg):
    if topic_id == "robot_fault":
        if parse_robot_fault(msg.data) is None:
            raise ValueError("无法解析急停状态")
    elif topic_id in ("color_info", "depth_info"):
        if (not msg.width or not msg.height or not all(map(isfinite, msg.k))
                or msg.k[0] <= 0 or msg.k[4] <= 0):
            raise ValueError("相机尺寸或内参无效")
    elif topic_id in ("color_raw", "depth_raw"):
        if topic_id == "color_raw":
            encodings = {"rgb8": 3, "bgr8": 3}
        else:
            encodings = {"16uc1": 2, "mono16": 2, "32fc1": 4}
        pixel_size = encodings.get(msg.encoding.lower())
        if (not pixel_size or not msg.width or not msg.height
                or msg.step < msg.width * pixel_size or len(msg.data) != msg.height * msg.step):
            raise ValueError("图像编码、尺寸或数据长度无效")
    elif topic_id in ("livox_cloud", "lidar_points"):
        if (not msg.width or not msg.height or not msg.point_step or not msg.fields
                or msg.row_step < msg.width * msg.point_step
                or len(msg.data) != msg.height * msg.row_step):
            raise ValueError("点云为空或数据布局无效")
    elif topic_id == "livox_custom":
        if not msg.point_num or len(msg.points) != msg.point_num:
            raise ValueError("点云为空或点数不符")
    elif topic_id in ("depth_zstd", "livox_zstd"):
        from .orin_zstd import decode_cloud, decode_depth
        decode = decode_depth if topic_id == "depth_zstd" else decode_cloud
        decode(msg)
    elif topic_id in ("color_compressed", "depth_compressed"):
        from . import rgbd_codec
        if topic_id == "color_compressed":
            rgbd_codec.jpeg_to_color(rgbd_codec.canonicalize_color_compressed(msg))
        else:
            rgbd_codec.png_to_depth(rgbd_codec.canonicalize_depth_compressed(msg))


@dataclass
class _Sample:
    spec: TopicSpec
    count: int = 0
    first: float = 0.0
    last: float = 0.0
    size: int = 0
    issue: str = ""

    def receive(self, message_type, data: bytes):
        from rclpy.serialization import deserialize_message

        self.last = monotonic()
        if self.count == 0:
            self.first = self.last
        self.count += 1
        self.size += len(data)
        if not self.issue:
            try:
                _validate(self.spec.topic_id, deserialize_message(data, message_type))
            except ImportError as exc:
                self.issue = f"无法加载解码器（{exc}）"
            except Exception as exc:
                self.issue = f"样本无效（{exc}）"

    def reading(self, elapsed, publishers):
        issue = self.issue
        conflicts = {info.topic_type for info in publishers} - {self.spec.msg_type}
        if conflicts:
            issue = f"类型不符（发现 {', '.join(sorted(conflicts))}，需要 {self.spec.msg_type}）"
        elif not issue and not self.count:
            issue = "有发布者但未收到消息" if publishers else "未发现发布者"
        hz = None
        if self.last > self.first:
            hz = (self.count - 1) / (self.last - self.first)
        return Reading(self.count, hz, self.size / elapsed, issue)


def probe(topic_ids: tuple[str, ...], *, seconds: float = 2.0) -> ProbeResult:
    """Count all received CDR bytes, including invalid and transient samples."""
    if not isfinite(seconds) or seconds <= 0:
        return ProbeResult({}, "采样时间必须为正数")
    try:
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message

        samples = {key: _Sample(BY_ID[key]) for key in topic_ids}
        with ExitStack() as cleanup:
            context = Context()
            cleanup.callback(context.try_shutdown)
            context.init(args=[])
            node = Node("record_probe", context=context, enable_rosout=False,
                        start_parameter_services=False)
            cleanup.callback(node.destroy_node)
            executor = SingleThreadedExecutor(context=context)
            cleanup.callback(executor.shutdown)
            executor.add_node(node)
            for sample in samples.values():
                spec = sample.spec
                qos = QoSProfile(depth=5, reliability=ReliabilityPolicy[spec.reliability.upper()],
                                 durability=DurabilityPolicy[spec.durability.upper()])
                try:
                    msg_type = get_message(spec.msg_type)
                    node.create_subscription(msg_type, spec.name, partial(sample.receive, msg_type),
                                             qos, raw=True)
                except Exception as exc:
                    sample.issue = f"订阅失败（{exc}）"

            start = monotonic()
            while (remaining := seconds - (monotonic() - start)) > 0:
                executor.spin_once(timeout_sec=min(0.1, remaining))  # Handle Ctrl+C on silent topics.
            elapsed = monotonic() - start
            return ProbeResult({
                key: sample.reading(elapsed, node.get_publishers_info_by_topic(sample.spec.name))
                for key, sample in samples.items()
            })
    except Exception as exc:
        return ProbeResult({}, f"ROS 采样失败（{exc}）")
