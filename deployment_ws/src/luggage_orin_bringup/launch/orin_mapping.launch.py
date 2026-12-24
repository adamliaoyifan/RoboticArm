"""One Mid-360 and one LiDAR map on Orin. The planning host supplies TF and joints."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.deploy_manifest import SITE_SCENE, semantic_srdf_text
from luggage_description.hardware_operation import resolve_hardware_arm
from luggage_description.operation_defaults import operation_observer_options
from luggage_description.runtime_profile import PROFILE_SENTINEL, load_profile
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_mapping.composition import map_observer_nodes
from luggage_mapping.configuration import owner_configuration


def _resolve_profile(context):
    description = Path(get_package_share_directory('luggage_description'))
    values = context.launch_configurations
    site = load_profile(values['profile_config'])
    arm = resolve_hardware_arm(description, site, values)
    if arm['occupancy_backend'] != 'observer' or arm['operation_o_sources'] != 'lidar':
        raise ValueError('Orin packing requires the LiDAR observer')
    context._operation_config = arm
    scene = values['scene_tf_config'] or site.get('scene_tf_config') or description / SITE_SCENE
    observer = values['observer_config_file'] or site.get('observer_config_file') or (
        Path(get_package_share_directory('uld_occ_observer')) / 'config/observer.yaml')
    return [SetLaunchConfiguration('scene_tf_config', str(scene)),
            SetLaunchConfiguration('observer_config_file', str(observer))]


def _map_nodes(context):
    description = Path(get_package_share_directory('luggage_description'))
    scene = LaunchConfiguration('scene_tf_config').perform(context)
    calibration = LaunchConfiguration('structure_calibration_file').perform(context)
    mount = LaunchConfiguration('structure_sensor_mount_id').perform(context)
    if bool(calibration) != bool(mount):
        raise ValueError('Structure calibration requires both a reviewed file and a sensor mount ID')
    arm = context._operation_config
    observer = LaunchConfiguration('observer_config_file').perform(context)
    owner = owner_configuration(
        backend='observer', scene=scene,
        resolution_override=arm['cargo_map_resolution_m'],
        observer_config=observer,
        **operation_observer_options(arm, arm['occupancy_backend'], arm['operation_o_sources'],
                                     observer_config=observer))
    urdf, _ = expand_and_patch(str(description / 'urdf/elfin_s20_with_camera.urdf.xacro'),
                               config_path=scene, xacro_args=[])
    srdf = semantic_srdf_text((description / 'config/S20_with_camera.srdf').read_text())
    nodes = map_observer_nodes(
        owner, use_sim_time=False, sources=arm['operation_o_sources'],
        payload_mask_padding_m=float(arm['operation_payload_mask_padding_m']),
        # At ~300 ms per fusion on Orin an eight-scan backlog alone exceeds
        # the 2 s preview budget. Bound waiting at both admission stages.
        ingress_queue_capacity=1, worker_queue_capacity=1,
        robot_description=urdf, robot_description_semantic=srdf,
        structure_calibration_file=calibration, structure_sensor_mount_id=mount,
        structure_geometry_hash=descriptor_from_scene_config(load_scene_tf_config(scene)).geometry_hash)
    return [Node(**kwargs) for kwargs in nodes]


def generate_launch_description():
    perception = Path(get_package_share_directory('luggage_perception')) / 'launch/orin_perception.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('profile_config', default_value=''),
        DeclareLaunchArgument('scene_tf_config', default_value=''),
        DeclareLaunchArgument('observer_config_file', default_value=''),
        DeclareLaunchArgument('cargo_map_resolution_m', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_elevation_stats_enabled', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_lidar_local_surface', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_lidar_ray_policy', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_prepare_budget_s', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_execution_budget_s', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('structure_calibration_file', default_value=''),
        DeclareLaunchArgument('structure_sensor_mount_id', default_value=''),
        OpaqueFunction(function=_resolve_profile),
        OpaqueFunction(function=_map_nodes),
        # The existing Orin entry owns the only driver and its PointCloud2 format.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(perception))),
    ])
