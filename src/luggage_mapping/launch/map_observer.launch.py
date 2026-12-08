"""Standalone shared map observation graph for simulation and Orin."""
from types import SimpleNamespace
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from luggage_mapping.composition import map_observer_nodes


DEFAULTS = dict(use_sim_time='false', sources='rgbd', observer_geometry_file='',
    observer_config_file='', lidar_topic='/livox/lidar', lidar_frame='livox_frame',
    require_settled='false', max_joint_velocity_rad_s='1.5', deskew_enabled='true',
    self_mask_padding_m='0.02', payload_mask_padding_m='0.040', ingress_queue_capacity='8', worker_queue_capacity='8',
    robot_description='', robot_description_semantic='')


def _nodes(context):
    values = {key: LaunchConfiguration(key).perform(context) for key in DEFAULTS}
    for key in ('use_sim_time', 'require_settled', 'deskew_enabled'):
        if values[key].lower() not in ('true', 'false'):
            raise ValueError(key + ' must be true or false')
        values[key] = values[key].lower() == 'true'
    for key in ('max_joint_velocity_rad_s', 'self_mask_padding_m', 'payload_mask_padding_m'):
        values[key] = float(values[key])
    for key in ('ingress_queue_capacity', 'worker_queue_capacity'):
        values[key] = int(values[key])
    owner = SimpleNamespace(backend='observer',
        geometry_file=values.pop('observer_geometry_file'),
        observer_config_file=values.pop('observer_config_file'))
    values['lidar_input_topic'] = values.pop('lidar_topic')
    return [Node(**kwargs) for kwargs in map_observer_nodes(owner, **values)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(key, default_value=value)
        for key, value in DEFAULTS.items()] + [OpaqueFunction(function=_nodes)])
