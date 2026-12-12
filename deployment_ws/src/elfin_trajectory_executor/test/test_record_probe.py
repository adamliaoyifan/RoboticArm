"""Recorder probe behavior with ROS serialization and no active DDS participants."""
import json
import struct
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState, PointCloud2, PointField
from std_msgs.msg import String
import zstandard

from elfin_trajectory_executor import record_probe
from elfin_trajectory_executor.record_profiles import RobotFault
from elfin_trajectory_executor.record_topics import BY_ID


@pytest.fixture
def ros(monkeypatch):
    context = Mock()
    node = Mock()
    executor = Mock()
    monkeypatch.setattr("rclpy.context.Context", lambda: context)
    monkeypatch.setattr("rclpy.node.Node", lambda *a, **kw: node)
    monkeypatch.setattr("rclpy.executors.SingleThreadedExecutor", lambda **kw: executor)
    return context, node, executor


def test_probe_observes_selected_inputs_and_isolates_subscription_failure(ros, monkeypatch):
    context, node, executor = ros
    inputs = ("color_raw", "tf_static", "robot_fault", "depth_raw", "livox_cloud",
              "joint_states", "clock_sync")
    callbacks = {}

    def subscribe(cls, name, callback, qos, *, raw):
        if name == BY_ID["clock_sync"].name:
            raise RuntimeError("unavailable")
        assert raw
        callbacks[name] = (cls, callback, qos)

    node.create_subscription.side_effect = subscribe
    node.get_publishers_info_by_topic.side_effect = lambda name: {
        "/elfin/robot_fault": [SimpleNamespace(topic_type="std_msgs/msg/String")],
        "/livox/lidar": [SimpleNamespace(topic_type="livox_ros_driver2/msg/CustomMsg")],
    }.get(name, [])
    now = 0.0
    monkeypatch.setattr(record_probe, "monotonic", lambda: now)
    color = serialize_message(Image(width=1, height=1, encoding="rgb8", step=3, data=b"rgb"))

    def spin(timeout_sec):
        nonlocal now
        assert 0 < timeout_sec <= 0.1
        assert set(callbacks) == {BY_ID[key].name for key in inputs[:-1]}
        cls, _, qos = callbacks["/joint_states"]
        assert cls is JointState and qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.durability == DurabilityPolicy.VOLATILE
        cls, image, qos = callbacks[BY_ID["color_raw"].name]
        assert cls is Image and qos.reliability == ReliabilityPolicy.BEST_EFFORT
        cls, static, qos = callbacks["/tf_static"]
        assert qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
        now = 0.1
        image(color)
        static(serialize_message(cls()))
        now = 0.6
        image(color)
        now = 2.0

    executor.spin_once.side_effect = spin
    result = record_probe.probe(inputs)
    assert not result.error
    readings = result.readings
    assert tuple(readings) == inputs
    assert readings["color_raw"] == record_probe.Reading(2, 2.0, len(color))
    assert readings["tf_static"].count == 1
    assert readings["tf_static"].hz is None
    assert readings["tf_static"].bytes_per_second > 0
    assert "未发现发布者" in readings["depth_raw"].issue
    assert "未收到消息" in readings["robot_fault"].issue
    assert "类型不符" in readings["livox_cloud"].issue
    assert "unavailable" in readings["clock_sync"].issue
    executor.shutdown.assert_called_once()
    node.destroy_node.assert_called_once()
    context.try_shutdown.assert_called_once()


@pytest.mark.parametrize("failure", [KeyboardInterrupt(), RuntimeError("DDS failure")])
def test_probe_cleans_up_and_preserves_interrupts(ros, failure):
    context, node, executor = ros
    executor.spin_once.side_effect = failure
    if isinstance(failure, KeyboardInterrupt):
        with pytest.raises(KeyboardInterrupt):
            record_probe.probe(("color_info",))
    else:
        assert "DDS failure" in record_probe.probe(("color_info",)).error
    executor.shutdown.assert_called_once()
    node.destroy_node.assert_called_once()
    context.try_shutdown.assert_called_once()


def _reading(topic_id, msg):
    sample = record_probe._Sample(BY_ID[topic_id])
    sample.receive(type(msg), serialize_message(msg))
    return sample.reading(2.0, [])


def test_fault_must_be_readable_by_trigger():
    payload = RobotFault(0, 0, 0, 0, 1, "idle", "").to_dict()
    assert not _reading("robot_fault", String(data=json.dumps(payload))).issue
    del payload["emergency_stop"]
    invalid = _reading("robot_fault", String(data=json.dumps(payload)))
    assert invalid.count == 1 and invalid.bytes_per_second > 0
    assert "急停" in invalid.issue


@pytest.mark.parametrize("topic_id", ["color_info", "depth_info"])
def test_intrinsics_must_have_dimensions_and_finite_focal_lengths(topic_id):
    info = CameraInfo(width=640, height=480)
    assert _reading(topic_id, info).issue
    info.k[0] = info.k[4] = 500.0
    info.k[8] = 1.0
    assert not _reading(topic_id, info).issue
    info.k[4] = float("nan")
    assert _reading(topic_id, info).issue


@pytest.mark.parametrize("topic_id,msg", [
    ("depth_raw", Image(width=2, height=1, step=4, encoding="16UC1", data=b"1234")),
    ("livox_cloud", PointCloud2(width=1, height=1, point_step=4, row_step=4,
                                fields=[PointField(name="x", datatype=7, count=1)], data=b"1234")),
])
def test_raw_payload_size(topic_id, msg):
    assert not _reading(topic_id, msg).issue
    msg.data.pop()
    assert "样本无效" in _reading(topic_id, msg).issue


@pytest.mark.parametrize("topic_id,fmt,version,meta", [
    ("depth_zstd", "16UC1; zstd", 0x10301, struct.pack("<IIIBH", 2, 1, 4, 0, 5) + b"16UC1"),
    ("livox_zstd", "pointcloud2; zstd", 0x102,
     struct.pack("<IIIIBBH", 1, 1, 4, 4, 0, 1, 1) + struct.pack("<HcIBI", 1, b"x", 0, 7, 1)),
])
def test_lzf1_requires_decodable_payload(topic_id, fmt, version, meta):
    header = struct.pack("<4sII", b"LZF1", version, len(meta)) + meta
    payload = zstandard.ZstdCompressor().compress(b"1234")
    assert not _reading(topic_id, CompressedImage(format=fmt, data=header + payload)).issue
    for invalid in [b"LZF1", header + b"broken", b"oops" + header[4:] + payload]:
        assert _reading(topic_id, CompressedImage(format=fmt, data=invalid)).issue


def test_compressed_images_need_decodable_pixels():
    from elfin_trajectory_executor.rgbd_codec import color_to_jpeg, depth_to_png

    rgb = Image(width=1, height=1, step=3, encoding="rgb8", data=b"abc")
    depth = Image(width=1, height=1, step=2, encoding="16UC1", data=b"ab")
    for key, msg in [("color_compressed", color_to_jpeg(rgb)),
                     ("depth_compressed", depth_to_png(depth))]:
        assert not _reading(key, msg).issue
        assert _reading(key, CompressedImage(format=msg.format, data=b"broken")).issue
