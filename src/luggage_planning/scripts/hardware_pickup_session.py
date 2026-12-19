#!/usr/bin/env python3
"""One planning-host session. Only an explicit arrival advances generation."""
from uuid import uuid4

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from luggage_description.runtime_identity import scene_revision_from_path
from luggage_perception.hardware_pickup_epoch import HardwarePickupEpoch, TOPIC
from luggage_perception.ros_hardware_pickup import epoch_qos


class PickupSession(Node):
    def __init__(self, *, context=None):
        super().__init__("hardware_pickup_session", context=context)
        self.session = str(uuid4())
        self.revision = scene_revision_from_path(self.declare_parameter("scene_tf_config", "").value)
        self.publisher = self.create_publisher(String, TOPIC, epoch_qos())
        self.epoch = None
        self.advance()
        self.create_service(Trigger, "/luggage/next_pickup_arrival", self.next_arrival)

    def advance(self):
        now = self.get_clock().now().nanoseconds
        if self.epoch and now <= self.epoch.after_ns:
            raise ValueError("pickup clock did not advance")
        sequence = self.epoch.arrival_sequence + 1 if self.epoch else 1
        self.epoch = HardwarePickupEpoch(self.session, sequence, now, self.revision)
        self.publisher.publish(String(data=self.epoch.encode()))
        self.get_logger().info(self.epoch.encode())

    def next_arrival(self, request, response):
        try:
            self.advance()
            response.success = True
            response.message = self.epoch.encode()
        except ValueError as error:
            response.success = False
            response.message = str(error)
        return response


def main():
    rclpy.init()
    node = PickupSession()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
