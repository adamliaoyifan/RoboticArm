"""One Mid-360 and one LiDAR map on Orin. The planning host supplies TF and joints."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.deploy_manifest import semantic_srdf_text
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_mapping.composition import map_observer_nodes
from luggage_mapping.configuration import owner_configuration


def _map_nodes(context):
    description = Path(get_package_share_directory('luggage_description'))
    scene = LaunchConfiguration('scene_tf_config').perform(context)
    calibration = LaunchConfiguration('structure_calibration_file').perform(context)
    mount = LaunchConfiguration('structure_sensor_mount_id').perform(context)
    if bool(calibration) != bool(mount):
        raise ValueError('Structure calibration requires both a reviewed file and a sensor mount ID')
    owner = owner_configuration(
        backend='observer', scene=scene,
        resolution_override=LaunchConfiguration('cargo_map_resolution_m').perform(context),
        observer_config=LaunchConfiguration('observer_config_file').perform(context)
        or str(Path(get_package_share_directory('uld_occ_observer')) / 'config/observer.yaml'))
    urdf, _ = expand_and_patch(str(description / 'urdf/elfin_s20_with_camera.urdf.xacro'),
                               config_path=scene, xacro_args=[])
    srdf = semantic_srdf_text((description / 'config/S20_with_camera.srdf').read_text())
    nodes = map_observer_nodes(
        owner, use_sim_time=False, sources='lidar',
        # At ~300 ms per fusion on Orin an eight-scan backlog alone exceeds
        # the 2 s preview budget. Bound waiting at both admission stages.
        ingress_queue_capacity=1, worker_queue_capacity=1,
        robot_description=urdf, robot_description_semantic=srdf,
        structure_calibration_file=calibration, structure_sensor_mount_id=mount,
        structure_geometry_hash=descriptor_from_scene_config(load_scene_tf_config(scene)).geometry_hash)
    folder = LaunchConfiguration('prescan', default='').perform(context)
    from luggage_mapping.configuration import lidar_dependencies
    path = LaunchConfiguration('preview_profile_file', default='').perform(context)
    digest = LaunchConfiguration('preview_profile_sha256', default='').perform(context)
    profile = None
    if path or digest:
        from luggage_description.sensor_extrinsics import load_preview
        if not folder:
            raise ValueError('G10 preview requires a prescan')
        profile = load_preview(path, digest)
    if folder:
        from hashlib import sha256
        from launch_ros.parameter_descriptions import ParameterValue
        from luggage_mapping.prescan import load_bundle
        import json
        legacy = LaunchConfiguration('legacy_masks_file', default='').perform(context)
        meta = load_bundle(folder, scene, sha256((urdf+srdf).encode()).hexdigest(),
                           owner=owner, urdf=urdf, profile=profile, self_mask=nodes[1]['parameters'][0],
                           legacy_masks=json.loads(Path(legacy).read_bytes()) if legacy else None)
        nodes[0]['parameters'][0].update(
            prescan_interval_ms=int(LaunchConfiguration('prescan_interval_ms', default='0').perform(context)),
            initial_checkpoint=ParameterValue(str(Path(folder)/'map.checkpoint'), value_type=str),
            initial_checkpoint_sha256=ParameterValue(meta['checkpoint_sha256'], value_type=str))
    else:
        lidar_dependencies(owner, urdf, profile)
    return [Node(**kwargs) for kwargs in nodes]


def generate_launch_description():
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    perception = Path(get_package_share_directory('luggage_perception')) / 'launch/orin_perception.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('pickup_policy', default_value='dynamic'),
        DeclareLaunchArgument('suction_contact_model_config', default_value=''),
        DeclareLaunchArgument('preview_suction_file', default_value=''),
        DeclareLaunchArgument('pickup_peak', default_value=''),
        DeclareLaunchArgument('pickup_contact_hash', default_value=''),
        DeclareLaunchArgument('prescan_interval_ms', default_value='0'),
        DeclareLaunchArgument('pickup_region_file', default_value=''),
        DeclareLaunchArgument('preview_profile_file', default_value=''),
        DeclareLaunchArgument('preview_profile_sha256', default_value=''),
        DeclareLaunchArgument('prescan', default_value=''),
        DeclareLaunchArgument('legacy_masks_file', default_value=''),
        DeclareLaunchArgument('scene_tf_config', default_value=str(scene)),
        DeclareLaunchArgument('observer_config_file', default_value=''),
        DeclareLaunchArgument('cargo_map_resolution_m', default_value=''),
        DeclareLaunchArgument('structure_calibration_file', default_value=''),
        DeclareLaunchArgument('structure_sensor_mount_id', default_value=''),
        OpaqueFunction(function=_map_nodes),
        # The existing Orin entry owns the only driver and its PointCloud2 format.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(perception))),
    ])
