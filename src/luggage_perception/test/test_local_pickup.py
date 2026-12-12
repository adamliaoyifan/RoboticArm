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
