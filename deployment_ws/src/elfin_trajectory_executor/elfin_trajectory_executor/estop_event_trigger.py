"""实机代码 (site / real-cell). Not part of the Gazebo simulation stack.

Turn a rising /elfin/robot_fault emergency_stop bit into one
event_recorder trigger. This node does not open CPS.
"""

from __future__ import annotations

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .record_profiles import (
    PROFILE_NAME,
    parse_robot_fault,
    rising_controller_estop,
    trigger_payload,
)


class EstopEventTrigger(Node):
    def __init__(self) -> None:
        super().__init__("estop_event_trigger")
        self.declare_parameter("fault_topic", "/elfin/robot_fault")
        self.declare_parameter("trigger_topic", "/event_recorder/trigger")
        self.declare_parameter("profile", PROFILE_NAME)
        fault_topic = str(self.get_parameter("fault_topic").value)
        trigger_topic = str(self.get_parameter("trigger_topic").value)
        self._profile = str(self.get_parameter("profile").value)
        self._previous = None
        self._pub = self.create_publisher(String, trigger_topic, 10)
        self.create_subscription(String, fault_topic, self._on_fault, 10)
        self.get_logger().info(
            "watching %s, trigger %s profile %s" % (fault_topic, trigger_topic, self._profile)
        )

    def _on_fault(self, msg: String) -> None:
        fault = parse_robot_fault(msg.data)
        if fault is None:
            return
        previous = self._previous
        self._previous = fault
        if not rising_controller_estop(previous, fault):
            return
        if self._pub.get_subscription_count() == 0:
            self.get_logger().error(
                "event_recorder is not subscribed. This edge was not sent, "
                "and it will not be retried."
            )
            return
        request_id = "estop_%d" % time.monotonic_ns()
        self._pub.publish(String(data=trigger_payload(self._profile, request_id, fault)))
        self.get_logger().info("trigger %s" % request_id)


def main() -> None:
    rclpy.init()
    node = EstopEventTrigger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
