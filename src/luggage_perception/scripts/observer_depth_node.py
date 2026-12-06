#!/usr/bin/env python3
"""Acquisition-driven depth conversion with separate stationary OCC admission."""
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState, PointCloud2
from std_msgs.msg import String

from luggage_perception.observer_depth import SettledDepthRays


class ObserverDepthNode(Node):
    def __init__(self):
        super().__init__('observer_depth')
        self.rays = SettledDepthRays(stride=self.declare_parameter('pixel_stride',4).value,
            max_rate_hz=float(self.declare_parameter('max_rate_hz',0.0).value))
        self.publisher = self.create_publisher(PointCloud2,'/luggage/observation/optical_points',10)
        # Diagnostic measured rays are not an occupancy input. Motion admission
        # remains on publisher above, before acquisition-time self masking.
        self.measured = self.create_publisher(PointCloud2,'/luggage/observation/optical_points_measured',10)
        self.status = self.create_publisher(String,'/luggage/observation/status',10)
        self.create_subscription(Image,'/luggage/preprocessed/camera/depth/image',
            lambda msg:self.receive('image',msg),qos_profile_sensor_data)
        self.create_subscription(CameraInfo,'/luggage/preprocessed/camera/depth/camera_info',
            lambda msg:self.receive('info',msg),qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',self.rays.joints,qos_profile_sensor_data)

    def receive(self, kind, message):
        self.rays.store(kind, message)
        self.update()

    def update(self):
        try:
            now_s = self.get_clock().now().nanoseconds/1e9
            cloud, reason = self.rays.convert_next(now_s)
            if cloud is not None:
                self.measured.publish(cloud)
                cloud, reason = self.rays.admit(cloud, now_s)
                if cloud is not None:
                    self.publisher.publish(cloud)
        except (ValueError, TypeError) as error:
            reason = 'DEPTH_REFUSED:'+str(error)
        self.status.publish(String(data=json.dumps(dict(reason=reason, **self.rays.counters))))


def main():
    rclpy.init()
    node = ObserverDepthNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
