"""Inspect the effective ROS context without launching devices or using the CLI daemon."""
import os
import rclpy
from rclpy.utilities import get_rmw_implementation_identifier

if __name__ == '__main__':
    rclpy.init()
    try:
        context = rclpy.get_default_context()
        print('ROS_DISTRO=' + os.environ['ROS_DISTRO'])
        print('ROS_DOMAIN_ID=' + str(context.get_domain_id()))
        print('RMW_IMPLEMENTATION=' + get_rmw_implementation_identifier())
        print('discovery=' + os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET'))
    finally:
        rclpy.try_shutdown()
