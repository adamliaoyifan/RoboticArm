"""Play a site bag in an isolated ROS domain with canonical camera and LiDAR inputs."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from elfin_trajectory_executor.recorded_inputs import replay_inputs


def _play(context):
    bag = LaunchConfiguration("bag").perform(context)
    qos = LaunchConfiguration("qos").perform(context)
    if not bag:
        raise RuntimeError("pass bag:=/path/to/rosbag")
    formats, custom = replay_inputs(bag)
    cmd = ["ros2", "bag", "play", bag, "--clock", "--delay", "1.0"]
    if qos:
        cmd.extend(["--qos-profile-overrides-path", qos])
    nodes = []
    if formats:
        nodes.append(Node(package="elfin_trajectory_executor", executable="d555_decompress",
                          output="screen", parameters=[{
                              "use_sim_time": True, "color_transport": "off",
                              "depth_transport": "off", **formats}]))
    if custom:
        cmd.extend(["--remap", "/livox/lidar:=/livox/lidar_custom"])
        nodes.append(Node(package="elfin_trajectory_executor", executable="livox_custom_to_cloud",
                          output="screen", parameters=[{
                              "use_sim_time": True, "input_topic": "/livox/lidar_custom",
                              "output_topic": "/livox/lidar"}]))
    nodes.append(ExecuteProcess(cmd=cmd, output="screen", name="ros2_bag_play"))
    return nodes


def generate_launch_description():
    pkg = Path(get_package_share_directory("elfin_trajectory_executor"))
    return LaunchDescription([
        DeclareLaunchArgument("bag", default_value=""),
        DeclareLaunchArgument("qos", default_value=str(pkg / "config/bag_qos_overrides.yaml")),
        OpaqueFunction(function=_play),
    ])
