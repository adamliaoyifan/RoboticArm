"""Humble bindings for the single hardware pickup session."""
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .hardware_pickup_epoch import PickupEpochLatch, TOPIC


def epoch_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def subscribe_epoch(node, revision, on_change=None):
    latch = PickupEpochLatch(revision)

    def receive(msg):
        try:
            if not latch.update(msg.data):
                return
        except ValueError as error:
            node.get_logger().error(str(error))
        if on_change:
            on_change(*latch.identity)

    node.create_subscription(String, TOPIC, receive, epoch_qos())
    return latch


def pickup_input(node, on_change, sim_callback, sim_qos, group=None):
    if node.declare_parameter("hardware_pickup", False).value:
        if node.get_parameter("use_sim_time").value:
            raise ValueError("hardware pickup requires the mapped ROS clock")
        if not node.has_parameter("frame_scene_revision"):
            node.declare_parameter("frame_scene_revision", "")
        return subscribe_epoch(node, node.get_parameter("frame_scene_revision").value, on_change)
    node.create_subscription(String, node.get_parameter("current_box_topic").value,
                             sim_callback, sim_qos, callback_group=group)
    return None
