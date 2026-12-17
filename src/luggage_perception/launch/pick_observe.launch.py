"""Shared camera pickup observation chain; drivers are owned by the caller."""
import os
from ament_index_python.packages import get_package_share_directory
from luggage_description.pickup_profile import launch_pickup, pickup_parameters
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _value(name, kind):
    return ParameterValue(LaunchConfiguration(name), value_type=kind)


def _nodes(context, base_pp, semantic):
    sim_time = _value("use_sim_time", bool)
    sim = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    profile = launch_pickup(context.launch_configurations, environment="sim" if sim else "hardware", camera=True)
    if profile.scene in ("g4", "g10") and LaunchConfiguration("top_surface_mode").perform(context) != "dynamic":
        raise ValueError("PREVIEW_REQUIRES_DYNAMIC_TOP")
    mode = LaunchConfiguration("pickup_mode")
    local = IfCondition(LaunchConfiguration("pickup_in_process")).evaluate(context)
    evidence = LaunchConfiguration("pickup_evidence_dir").perform(context)
    if evidence == "auto" and not (local and mode.perform(context) == "event"):
        evidence = ""
    override = LaunchConfiguration("d555_compressed_override").perform(context)
    compressed = override.lower() in ("true", "1", "yes", "on")
    pp = [base_pp, LaunchConfiguration("preprocessor_config")]
    segmentation = {
        "use_sim_time": sim_time, "pickup_mode": mode,
        "device": LaunchConfiguration("semantic_device"),
        "self_body_camera_frame": _value("self_body_camera_frame", str),
        "require_backend": _value("require_backend", str),
        "workspace_accept_enabled": _value("workspace_accept_enabled", bool),
        "publish_overlay": _value("publish_overlay", bool),
        "max_rate_hz": _value("max_rate_hz", float),
    }
    region = LaunchConfiguration("pickup_region_file", default="").perform(context)
    if region:
        segmentation["pickup_region_file"] = ParameterValue(region, value_type=str)
    detection = {
        **pickup_parameters(profile),
        "scene_tf_config": LaunchConfiguration("scene_tf_config"),
        "use_semantic": True, "pickup_mode": mode, "use_sim_time": sim_time,
        "publish_box_top": _value("publish_box_top", bool),
        "async_suction": _value("async_suction", bool),
        "publish_plane_trace": _value("publish_plane_trace", bool),
        "publish_suction_top_domain": _value("publish_suction_top_domain", bool),
        "pickup_evidence_dir": ParameterValue(evidence, value_type=str),
        "depth_topic": "/luggage/preprocessed/camera/depth/image",
        "cloud_max_age_sec": _value("cloud_max_age_sec", float),
        "estimate_retry_count": _value("estimate_retry_count", int),
        "estimate_retry_period_sec": _value("estimate_retry_period_sec", float),
        "support_mode": "auto", "platform_z": "", "suitcase_update_timeout_sec": 0.0,
        "crop_to_workspace": False, "top_surface_mode": _value("top_surface_mode", str),
    }
    for name in ("preview_profile_file", "preview_profile_sha256"):
        value = LaunchConfiguration(name, default="").perform(context)
        if value:
            detection[name] = ParameterValue(value, value_type=str)
    if "preview_profile_file" in detection:
        from luggage_description.scene_tf_config_utils import container_outer_dimensions, load_scene_tf_config
        scene = load_scene_tf_config(LaunchConfiguration("scene_tf_config").perform(context))
        detection["preview_uld_size_xy"] = list(container_outer_dimensions(scene)[:2])
    if local:
        args = []
        if IfCondition(LaunchConfiguration("pickup_compatibility_outputs")).evaluate(context):
            args.append("--mirror")
        if override != "profile":
            args.extend(["--d555", "compressed" if compressed else "raw"])
        return [Node(package="luggage_perception", executable="pickup_pipeline_node.py",
                     output="screen", parameters=[*pp, semantic, segmentation, detection],
                     arguments=args, additional_env={"OPENBLAS_NUM_THREADS": "1"})]

    camera = {"use_sim_time": sim_time}
    if override != "profile":
        suffix = "/compressed" if compressed else ""
        camera.update({
            "input.use_compressed": compressed,
            "input.color_image": "/camera/d555/color/image_raw" + suffix,
            "input.depth_image": "/camera/d555/aligned_depth_to_color/image_raw" + suffix,
        })

    def stage(name, parameters):
        return Node(package="luggage_perception", executable=name + "_node.py", name=name,
                    output="screen", parameters=parameters)

    return [
        stage("sensor_preprocessor", [*pp, camera]),
        stage("semantic_segmenter", [semantic, segmentation]),
        stage("semantic_point_filter", [semantic, {"use_sim_time": sim_time}]),
        stage("luggage_detector", [detection]),
    ]


def generate_launch_description():
    perc_share = get_package_share_directory('luggage_perception')
    desc_share = get_package_share_directory('luggage_description')
    base_pp = os.path.join(perc_share, 'config', 'sensor_preprocessor.yaml')
    semantic = os.path.join(perc_share, 'config', 'semantic_segmenter.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('pickup_policy', default_value='dynamic'),
        DeclareLaunchArgument('suction_contact_model_config', default_value=''),
        DeclareLaunchArgument('preview_suction_file', default_value=''),
        DeclareLaunchArgument('pickup_peak', default_value=''),
        DeclareLaunchArgument('pickup_contact_hash', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scene_tf_config', default_value=os.path.join(desc_share, 'config', 'scene_tf_deploy_update.yaml')),
        DeclareLaunchArgument('preprocessor_config', default_value=os.path.join(perc_share, 'config', 'preprocessor_d555_orin.yaml')),
        DeclareLaunchArgument('semantic_device', default_value='cuda'),
        DeclareLaunchArgument('pickup_in_process', default_value='false'),
        DeclareLaunchArgument('publish_box_top', default_value='false'),
        DeclareLaunchArgument('async_suction', default_value='false'),
        DeclareLaunchArgument('publish_plane_trace', default_value='false'),
        DeclareLaunchArgument('publish_suction_top_domain', default_value='false'),
        DeclareLaunchArgument('pickup_compatibility_outputs', default_value='false'),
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
        OpaqueFunction(function=_nodes, args=[base_pp, semantic]),
    ])
