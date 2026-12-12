"""Play a site bag in an isolated ROS domain with canonical camera and LiDAR inputs."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from elfin_trajectory_executor.recorded_inputs import replay_inputs


def _play(context):
    bag = LaunchConfiguration("bag").perform(context)
    qos = LaunchConfiguration("qos").perform(context)
    if not bag:
        raise RuntimeError("pass bag:=/path/to/rosbag")
    formats, custom = replay_inputs(bag)
    cmd = ["ros2", "bag", "play", bag, "--clock"]
    zstd = formats.get("lidar_zstd", False) or formats.get("depth_transport") == "zstd"
    start_paused = IfCondition(LaunchConfiguration("start_paused")).evaluate(context)
    if zstd or start_paused:
        cmd.append("--start-paused")
    builtin = qos == "auto"
    if builtin:
        config = Path(get_package_share_directory("elfin_trajectory_executor")) / "config"
        qos = str(config / ("orin_replay_qos.yaml" if zstd else "bag_qos_overrides.yaml"))
    if qos:
        cmd.extend(["--qos-profile-overrides-path", qos])
    nodes = []
    if formats:
        nodes.append(Node(package="elfin_trajectory_executor", executable="d555_decompress",
                          output="screen", on_exit=Shutdown() if zstd else None,
                          parameters=[{
                              "resume_on_ready": zstd and not start_paused,
                              "reliable_zstd": zstd and builtin,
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
    return LaunchDescription([
        DeclareLaunchArgument("bag", default_value=""),
        DeclareLaunchArgument("qos", default_value="auto"),
        DeclareLaunchArgument("start_paused", default_value="false",
                              description="Let the consumer resume after all inputs are discovered."),
        OpaqueFunction(function=_play),
    ])
