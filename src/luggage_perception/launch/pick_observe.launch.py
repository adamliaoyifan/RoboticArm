"""Shared camera pickup observation chain; drivers are owned by the caller."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _preprocessor(context, base_pp):
    override = LaunchConfiguration('d555_compressed_override').perform(context)
    params = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    if override != "profile":
        compressed = override.lower() in ("true", "1", "yes", "on")
        suffix = "/compressed" if compressed else ""
        params.update({
            "input.use_compressed": compressed,
            "input.color_image": "/camera/d555/color/image_raw" + suffix,
            "input.depth_image": "/camera/d555/aligned_depth_to_color/image_raw" + suffix,
        })
    return [Node(package="luggage_perception", executable="sensor_preprocessor_node.py",
                 name="sensor_preprocessor", output="screen",
                 parameters=[base_pp, LaunchConfiguration("preprocessor_config"), params])]


def generate_launch_description():
    perc_share = get_package_share_directory('luggage_perception')
    desc_share = get_package_share_directory('luggage_description')
    base_pp = os.path.join(perc_share, 'config', 'sensor_preprocessor.yaml')
    semantic = os.path.join(perc_share, 'config', 'semantic_segmenter.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scene_tf_config', default_value=os.path.join(desc_share, 'config', 'scene_tf_deploy_update.yaml')),
        DeclareLaunchArgument('preprocessor_config', default_value=os.path.join(perc_share, 'config', 'preprocessor_d555_orin.yaml')),
        DeclareLaunchArgument('semantic_device', default_value='cuda'),
        DeclareLaunchArgument('pickup_evidence_dir', default_value=''),
        DeclareLaunchArgument('pickup_mode', default_value='continuous',
                              choices=['continuous', 'request', 'event']),
        DeclareLaunchArgument('require_backend', default_value='yolo_world'),
        DeclareLaunchArgument('workspace_accept_enabled', default_value='false'),
        DeclareLaunchArgument('self_body_camera_frame', default_value='d555_color_optical_frame'),
        DeclareLaunchArgument('publish_overlay', default_value='true'),
        DeclareLaunchArgument('max_rate_hz', default_value='0.0'),
        DeclareLaunchArgument('cloud_max_age_sec', default_value='8.0'),
        DeclareLaunchArgument('estimate_retry_count', default_value='4'),
        DeclareLaunchArgument('estimate_retry_period_sec', default_value='0.25'),
        DeclareLaunchArgument('top_surface_mode', default_value='dynamic'),
        DeclareLaunchArgument('d555_compressed_override', default_value='profile'),
        OpaqueFunction(function=_preprocessor, args=[base_pp]),
            Node(
                package="luggage_perception",
                executable="semantic_segmenter_node.py",
                name="semantic_segmenter",
                output="screen",
                parameters=[
                    semantic,
                    {
                        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                        "pickup_mode": LaunchConfiguration("pickup_mode"),
                        "device": LaunchConfiguration("semantic_device"),
                        "self_body_camera_frame": ParameterValue(LaunchConfiguration("self_body_camera_frame"), value_type=str),
                        "require_backend": ParameterValue(LaunchConfiguration("require_backend"), value_type=str),
                        "workspace_accept_enabled": ParameterValue(LaunchConfiguration("workspace_accept_enabled"), value_type=bool),
                        "publish_overlay": ParameterValue(
                            LaunchConfiguration("publish_overlay"),
                            value_type=bool,
                        ),
                        "max_rate_hz": ParameterValue(LaunchConfiguration("max_rate_hz"), value_type=float),
                    },
                ],
            ),
            Node(
                package="luggage_perception",
                executable="semantic_point_filter_node.py",
                name="semantic_point_filter",
                output="screen",
                parameters=[semantic, {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
            ),
            Node(
                package="luggage_perception",
                executable="luggage_detector_node.py",
                name="luggage_detector",
                output="screen",
                parameters=[{
                    "scene_tf_config": LaunchConfiguration("scene_tf_config"),
                    "use_semantic": True,
                    "pickup_evidence_dir": ParameterValue(LaunchConfiguration("pickup_evidence_dir"), value_type=str),
                    "pickup_mode": LaunchConfiguration("pickup_mode"),
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "depth_topic": "/luggage/preprocessed/camera/depth/image",
                    "cloud_max_age_sec": ParameterValue(LaunchConfiguration("cloud_max_age_sec"), value_type=float),
                    "estimate_retry_count": ParameterValue(LaunchConfiguration("estimate_retry_count"), value_type=int),
                    "estimate_retry_period_sec": ParameterValue(LaunchConfiguration("estimate_retry_period_sec"), value_type=float),
                    "support_mode": "auto",
                    "platform_z": "",
                    "suitcase_update_timeout_sec": 0.0,
                    "crop_to_workspace": False,
                    "top_surface_mode": ParameterValue(LaunchConfiguration("top_surface_mode"), value_type=str),
                }],
            ),
    ])
