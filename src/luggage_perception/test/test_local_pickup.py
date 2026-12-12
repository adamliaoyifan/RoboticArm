"""Exercise rclpy callbacks, ordering, bounded queues and optional DDS mirrors."""
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from luggage_perception.local_pickup import LocalPickup


@pytest.fixture
def camera():
    context = Context()
    rclpy.init(context=context)
    node = Node("test_pickup_camera", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node, executor
    finally:
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()


@pytest.mark.parametrize("mirror", [False, True])
def test_bounded_references_and_mirror(camera, mirror):
    node, executor = camera
    local = LocalPickup(mirror)
    qos = QoSProfile(depth=1)
    output = local.output(node, Image, "local_image", qos)
    received, wire = [], []
    local.connect(node, Image, "/local_image", received.append, qos)
    node.create_subscription(Image, "local_image", wire.append, qos)
    assert node.count_publishers("local_image") == int(mirror)
    assert output.get_subscription_count() >= 1
    first, latest = Image(width=1), Image(width=2)
    output.publish(first)
    output.publish(latest)
    for _ in range(10):
        executor.spin_once(timeout_sec=0.05)
        if received and (not mirror or wire):
            break
    assert len(received) == 1 and received[0] is latest
    assert [msg.width for msg in wire] == ([2] if mirror else [])


def test_mismatched_profile_fails_closed(camera):
    node, _ = camera
    local = LocalPickup()
    qos = QoSProfile(depth=1)
    local.output(node, Image, "rgb", qos)
    with pytest.raises(ValueError, match="duplicate"):
        local.output(node, Image, "rgb", qos)
    with pytest.raises(ValueError, match="unconnected"):
        local.connect(node, Image, "depth", print, qos)


def test_instance_available_when_label_triggers_depth_join(camera):
    node, executor = camera
    local = LocalPickup()
    qos = QoSProfile(depth=2)
    order = []
    for stream in ("depth", "instance", "mask"):
        output = local.output(node, Image, stream, qos)
        local.connect(node, Image, stream, lambda msg, s=stream: order.append(s), qos)
        output.publish(Image())
    executor.spin_once(timeout_sec=0.2)
    assert order == ["depth", "instance", "mask"]


def test_recording_precedes_mailbox_eviction(camera):
    from unittest.mock import Mock

    node, executor = camera
    local = LocalPickup()
    qos = QoSProfile(depth=1)
    output = local.output(node, Image, 'rgb', qos)
    evidence = Mock()
    output.record_to(evidence, 'rgb')
    assert output.get_subscription_count() == 0
    received = []
    local.connect(node, Image, 'rgb', received.append, qos)
    first, last = Image(width=1), Image(width=2)
    output.publish(first)
    output.publish(last)
    assert evidence.note.call_args_list[0].args[1] is first
    executor.spin_once(timeout_sec=0.2)
    assert received == [last]


@pytest.mark.parametrize('recording', ['disabled', 'auto'])
def test_local_pipeline_has_no_intermediate_ros_readers(monkeypatch, tmp_path, recording):
    from pathlib import Path

    monkeypatch.syspath_prepend(str(Path(__file__).parents[1] / "scripts"))
    from pickup_pipeline_node import (
        LuggageDetector, SemanticPointFilterNode, SemanticSegmenterNode, SensorPreprocessorNode,
        connect_recording)

    config = Path(__file__).parents[1] / "config/preprocessor_d555_orin.yaml"
    monkeypatch.setenv("HOME", str(tmp_path))
    rclpy.init(args=["--ros-args", "--params-file", str(config),
                     "-p", "backend:=stub", "-p", "use_semantic:=true",
                     "-p", "pickup_mode:=event", "-p", "pickup_evidence_dir:=" + recording])
    local = LocalPickup()
    stages = []
    try:
        for stage in (SensorPreprocessorNode, SemanticSegmenterNode,
                      SemanticPointFilterNode, LuggageDetector):
            stages.append(stage(local))
        capture = stages[-1].pickup_evidence
        connect_recording(capture, *stages[:3])
        assert (capture is not None) == (recording == 'auto')
        assert (tmp_path / 'robotarm_bags/picks').exists() == (recording == 'auto')
        products = {
            "/luggage/preprocessed/camera/" + name
            for name in ("color/image", "depth/image", "color/camera_info", "depth/camera_info")
        } | {"/luggage/semantic/" + name
             for name in ("mask", "instance_mask", "cargo_points", "yolo_detections")}
        assert not products.intersection(
            sub.topic_name for stage in stages for sub in stage.subscriptions)
        assert not products.intersection(
            pub.topic_name for stage in stages for pub in stage.publishers)
    finally:
        for stage in reversed(stages):
            stage.destroy_node()
            if isinstance(stage, SemanticPointFilterNode):
                stage.shutdown_tf()
        rclpy.try_shutdown()
