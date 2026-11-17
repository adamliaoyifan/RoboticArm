"""Read-only V2 tools against an existing O/MoveIt scene; no map or motion owner.

The explicit parameter file supplies the same model, scene, O owner files and
collision policy as the running production stack. A separate namespace is not
a substitute for identity admission. No vacuum or action executor is launched.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    parameters = [LaunchConfiguration('model_parameters'),dict(use_sim_time=False,
        diagnostics_only=True,enable_legacy_interfaces=False,enable_joint_operation=False)]
    return LaunchDescription([
        DeclareLaunchArgument('model_parameters',description='Exact model/scene/O/collision-policy parameter file'),
        DeclareLaunchArgument('start_native_backends',default_value='false',
            description='Leave false when the production stack already owns these shared native services'),
        *[Node(package=package,executable=executable,name=name,output='screen',parameters=parameters)
          for package,executable,name in (
            ('luggage_packing','placement_planner_node.py','placement_planner'),
            ('luggage_planning','trajectory_selector_node.py','trajectory_selector'),
            ('luggage_planning','waypoint_generator_node.py','waypoint_generator'),
            ('luggage_planning','motion_planner_node.py','planning_diagnostics'))],
        *[Node(package='luggage_planning',executable=executable,name=name,output='screen',parameters=parameters,
               condition=IfCondition(LaunchConfiguration('start_native_backends')))
          for executable,name in (('grasp_local_check_node','grasp_local_check'),
            ('snapshot_joint_path_node','snapshot_joint_path'),('validate_route_node','validate_route_v2'))],
    ])
