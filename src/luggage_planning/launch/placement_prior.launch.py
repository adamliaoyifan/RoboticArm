"""Read-only prior sidecar; OCC and MoveIt remain externally owned.

No robot execution, perception trigger, map reset or scene update is started.
The frame revision must match the running production planning stack.
"""
import os
import json
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
    from luggage_description.scene_tf_publisher import rpy_to_quaternion
    from launch_ros.parameter_descriptions import ParameterValue
    from luggage_description.runtime_identity import scene_revision_from_path
    from luggage_planning.placement_prior.replay_model import installed_model, verified_model
    revision = LaunchConfiguration('frame_scene_revision').perform(context)
    scene_path = LaunchConfiguration('scene_tf_config').perform(context)
    if not revision:
        raise ValueError('placement_prior requires the running frame_scene_revision')
    directory = LaunchConfiguration('replay_model_dir').perform(context)
    expected = LaunchConfiguration('replay_model_sha256').perform(context)
    service = LaunchConfiguration('map_parameter_service').perform(context)
    evidence = LaunchConfiguration('evidence_dir').perform(context)
    if directory or expected:
        if (not directory or not expected or context.environment.get('ROS_DOMAIN_ID') != '8'
                or service != '/recorded_occ/get_parameters' or not evidence
                or revision != scene_revision_from_path(scene_path)):
            raise ValueError('archived model requires isolated recorded prior fixtures')
        pair = verified_model(scene_path, expected, Path(directory))
        xml = ParameterValue(pair.urdf, value_type=str)
        semantic = ParameterValue(pair.srdf, value_type=str)
    else:
        xml, semantic = installed_model(scene_path)
    translation, rpy = origin_in_world(load_scene_tf_config(scene_path))
    with open(os.path.join(get_package_share_directory('elfin_moveit_config'), 'config', 'kinematics.yaml')) as stream:
        kinematics = yaml.safe_load(stream)
    model = {'robot_description': xml, 'robot_description_semantic': semantic}
    return [
        Node(package='luggage_planning', executable='grasp_local_check_node',
             name='grasp_local_check', output='screen',
             parameters=[model, {'robot_description_kinematics': kinematics}]),
        Node(package='luggage_planning', executable='placement_tool_check_node',
             name='placement_tool_check', output='screen', parameters=[model]),
        Node(package='luggage_planning', executable='place_prior_node.py', name='place_prior',
             output='screen', parameters=[model, {
                 'frame_scene_revision': revision,
                 'evidence_dir': evidence,
                 'container_translation': list(map(float, translation)),
                 'container_quaternion_xyzw': list(map(float, rpy_to_quaternion(rpy))),
                 'collision_margin_m': float(LaunchConfiguration('collision_margin_m').perform(context)),
                 'map_parameter_service': service,
                 'prefetch_enabled': LaunchConfiguration('prefetch_enabled').perform(context).lower()=='true',
                 'prefetch_quiet_s': float(LaunchConfiguration('prefetch_quiet_s').perform(context)),
                 'prefetch_box_wdh': [float(v) for v in json.loads(LaunchConfiguration('prefetch_box_wdh').perform(context))],
                 'prefetch_grasps_flat': [float(v) for v in json.loads(LaunchConfiguration('prefetch_grasps_flat').perform(context))],
             }]),
    ]


def generate_launch_description():
    share = get_package_share_directory('luggage_description')
    return LaunchDescription([
        DeclareLaunchArgument('scene_tf_config', default_value=os.path.join(share, 'config', 'scene_tf_deploy_update.yaml')),
        DeclareLaunchArgument('frame_scene_revision', default_value=''),
        DeclareLaunchArgument('evidence_dir', default_value=''),
        DeclareLaunchArgument('replay_model_dir', default_value=''),
        DeclareLaunchArgument('replay_model_sha256', default_value=''),
        DeclareLaunchArgument('collision_margin_m', default_value='0.0'),
        DeclareLaunchArgument('map_parameter_service', default_value='/cargo_volume_mapper/get_parameters'),
        DeclareLaunchArgument('prefetch_enabled', default_value='false'),
        DeclareLaunchArgument('prefetch_quiet_s', default_value='2.0'),
        DeclareLaunchArgument('prefetch_box_wdh', default_value='[0,0,0]'),
        DeclareLaunchArgument('prefetch_grasps_flat', default_value='[0,0,0,0,0,0,0]'),
        OpaqueFunction(function=_nodes),
    ])
