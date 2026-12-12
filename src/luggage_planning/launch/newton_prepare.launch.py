"""Read-only Prepare owner on the isolated Newton graph. No motion or driver nodes."""
import os
from pathlib import Path
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from luggage_planning.deploy.ranker_launch import launch_ranker, ranker_binding


def _prepare(context):
    config = context.launch_configurations
    world = config['world']
    if (not re.fullmatch('[A-Za-z][A-Za-z0-9_]{0,62}', world)
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not int(os.environ.get('ROS_DOMAIN_ID', '0'))):
        raise ValueError('ISOLATED_LOCAL_SIMULATION_DOMAIN_REQUIRED')
    parameters = Path(config['prepare_parameters'])
    if not parameters.is_absolute() or not parameters.is_file():
        raise ValueError('PREPARE_PARAMETERS_REQUIRED')
    selection = launch_ranker(config)
    namespace = '/simulation/newton/' + world
    strings = dict(position_ranker='native', policy_weights='', policy_weights_sha256='',
                   policy_manifest_sha256='', search_mode=selection.search_mode,
                   scene_tf_config=config['scene_tf_config'])
    strings.update(ranker_binding(selection))
    return [Node(package='luggage_planning', executable='joint_operation_prepare_node.py',
                 name='joint_operation_prepare', namespace=namespace, output='screen',
                 parameters=[str(parameters), {k: ParameterValue(v, value_type=str) for k, v in strings.items()}],
                 remappings=[(service, namespace + service) for service in
                             ('/joint_operation/prepare', '/joint_operation/check_prepared')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world'),
        DeclareLaunchArgument('prepare_parameters'),
        DeclareLaunchArgument('scene_tf_config'),
        DeclareLaunchArgument('operation_search_mode', default_value='batched'),
        DeclareLaunchArgument('operation_position_ranker', default_value='native'),
        DeclareLaunchArgument('operation_policy_weights', default_value=''),
        OpaqueFunction(function=_prepare),
    ])
