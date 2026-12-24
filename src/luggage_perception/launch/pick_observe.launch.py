"""Shared camera pickup observation chain; drivers are owned by the caller."""
import os
from ament_index_python.packages import get_package_share_directory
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
    hardware = IfCondition(LaunchConfiguration("hardware_pickup", default="false")).evaluate(context)
    epoch = {"hardware_pickup": hardware}
    scene = LaunchConfiguration("scene_tf_config").perform(context)
    if not scene:
        name = "scene_tf_site_20261210.yaml" if hardware else "scene_tf_deploy_update.yaml"
        scene = os.path.join(get_package_share_directory("luggage_description"), "config", name)
    if hardware:
        from luggage_description.runtime_identity import scene_revision_from_path
        epoch["frame_scene_revision"] = scene_revision_from_path(scene)
    mode = LaunchConfiguration("pickup_mode")
    local = IfCondition(LaunchConfiguration("pickup_in_process")).evaluate(context)
    evidence = LaunchConfiguration("pickup_evidence_dir").perform(context)
    if evidence == "auto" and not (local and mode.perform(context) == "event"):
        evidence = ""
    override = LaunchConfiguration("d555_compressed_override").perform(context)
    compressed = override.lower() in ("true", "1", "yes", "on")
    pp = [base_pp, LaunchConfiguration("preprocessor_config")]
    segmentation = {
        **epoch,
        "use_sim_time": sim_time, "pickup_mode": mode,
        "device": LaunchConfiguration("semantic_device"),
        "self_body_camera_frame": _value("self_body_camera_frame", str),
        "require_backend": _value("require_backend", str),
        "workspace_accept_enabled": _value("workspace_accept_enabled", bool),
        "publish_overlay": _value("publish_overlay", bool),
        "max_rate_hz": _value("max_rate_hz", float),
    }
    from luggage_perception.pickup_parameters import detector_parameters
    detection = detector_parameters(
        scene=scene, sim_time=sim_time, semantic=True,
        mode=mode, top_surface_mode=_value("top_surface_mode", str),
        publish_domain=_value("publish_suction_top_domain", bool),
        cloud_max_age_sec=_value("cloud_max_age_sec", float))
    detection.update(**epoch, pickup_evidence_dir=ParameterValue(evidence, value_type=str),
                     estimate_retry_count=_value("estimate_retry_count", int),
                     estimate_retry_period_sec=_value("estimate_retry_period_sec", float),
                     crop_to_workspace=False)
    if LaunchConfiguration("frozen_suction_lifetime_s").perform(context):
        detection["frozen_suction_lifetime_s"] = _value("frozen_suction_lifetime_s", float)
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
        stage("semantic_point_filter", [semantic, {"use_sim_time": sim_time, **epoch}]),
        stage("luggage_detector", [detection]),
    ]


def generate_launch_description():
    perc_share = get_package_share_directory('luggage_perception')
    base_pp = os.path.join(perc_share, 'config', 'sensor_preprocessor.yaml')
    semantic = os.path.join(perc_share, 'config', 'semantic_segmenter.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('hardware_pickup', default_value='false',
                              description='Subscribe to the planning host hardware pickup epoch.'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scene_tf_config', default_value=''),
        DeclareLaunchArgument('preprocessor_config', default_value=os.path.join(perc_share, 'config', 'preprocessor_d555_orin.yaml')),
        DeclareLaunchArgument('semantic_device', default_value='cuda'),
        DeclareLaunchArgument('pickup_in_process', default_value='false'),
        DeclareLaunchArgument('publish_suction_top_domain', default_value='false'),
        DeclareLaunchArgument('frozen_suction_lifetime_s', default_value=''),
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
