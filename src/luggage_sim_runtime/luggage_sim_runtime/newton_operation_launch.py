"""Planning-host half of the production operation graph for the Newton world.

The world side supplies the clock, controllers, TF, vacuum and detector.
The planning host adds the shared operation graph and Newton motion settings.
"""
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from launch_ros.actions import Node

from luggage_planning.deploy import production_nodes

from luggage_sim_runtime.operation_launch import operation_composition, validate_operation_selection


def floor_range_error_m(robot_xml):
    """Use the same Mid-360 range bin as LiveScene.scan, independent of self masking."""
    bins = ET.fromstring(robot_xml).findall(".//sensor[@name='mid360s']/lidar/range/resolution")
    if len(bins) != 1:
        raise ValueError('NEWTON_MID360_RANGE_RESOLUTION_REQUIRED')
    resolution = float(bins[0].text)
    if not math.isfinite(resolution) or resolution <= 0.:
        raise ValueError('INVALID_SIMULATED_RANGE_RESOLUTION')
    return resolution / 2.


def controller_manager_probe_node(operation_run_dir):
    """Fresh run-scoped controller receipt before the driver admits readiness.

    The evidence root is this run's fresh operation directory, so the receipt
    the shared driver verifies can only come from this launch's probe.
    """
    return Node(package='luggage_sim_runtime', executable='controller_manager_probe.py',
                name='controller_manager_probe', output='screen',
                additional_env={'ELFIN_STARTUP_EVIDENCE_DIR':
                                str(Path(operation_run_dir)/'startup')})


def newton_operation_composition(config, robot_xml, semantic_xml):
    """Use the production owner and compensated LiDAR front end exactly once."""
    if (config.get('operation_cpp_decision') != 'true'
            or config.get('operation_vertical_policy_file') != 'builtin_adaptive'
            or config.get('operation_lidar_ray_policy') != 'bounded_surface'):
        raise ValueError('NEWTON_NATIVE_VERTICAL_PROFILE_REQUIRED')
    if config['operation_o_sources'] != 'lidar':
        raise ValueError('NEWTON_OPERATION_REQUIRES_LIDAR_ONLY_OBSERVATION')
    if not validate_operation_selection(config):
        raise ValueError('OPERATION_SELECTION_REFUSED')
    nodes, runtime = operation_composition(
        config, robot_xml, semantic_xml, lidar_deskew=True,
        lidar_floor_range_error_m=floor_range_error_m(robot_xml))
    nodes = [controller_manager_probe_node(config['operation_run_dir'])] + nodes
    return nodes + _motion_nodes(config, runtime), runtime


def _motion_nodes(config, runtime):
    robot = {'robot_description': runtime['robot_description']}
    semantic = {'robot_description_semantic': runtime['robot_description_semantic']}
    moveit = production_nodes.moveit_config(robot)
    # The entry survey can graze the rim between OMPL validity samples.
    # Check shorter edges here as well as the independent measured-step guard.
    ompl = moveit.planning_pipelines['ompl']
    # TOTG runs after OMPL checks the path. Its default 0.1 rad corner
    # rounding and 100 ms resampling can cut across the rim on survey moves.
    ompl.update(path_tolerance=.001, resample_dt=.01, min_angle_change=.0001)
    arm = ompl['elfin_arm']
    arm['longest_valid_segment_fraction'] = min(arm['longest_valid_segment_fraction'], .0002)
    frame = {'frame_scene_revision': runtime['frame_scene_revision']}
    scene, motion = production_nodes.simulation_motion_nodes(config, frame, runtime)
    # Only the simulation motion owner loads the verified execution mesh.
    motion["parameters"].append(dict(operation_exploration_uld_guard=True))
    # Allow slow simulated clocks to supply the same 0.5 s of stable measurements.
    # The action deadline still bounds this wall-clock wait.
    if os.environ.get("ELFIN_SIM_PICKUP_TRUTH") == "1":
        motion["parameters"].append(dict(settle_timeout=120.0))
    return [
        # Humble destroys controller callbacks after unloading their DSO.
        # Keep that plugin mapped for the lifetime of move_group only.
        Node(**production_nodes.move_group(moveit.to_dict(), semantic, use_sim_time=True,
                                           allow_trajectory_execution=True),
             additional_env={'LD_PRELOAD': 'libmoveit_simple_controller_manager.so'}),
        Node(**scene),
        Node(**motion),
        Node(**production_nodes.validate_route(dict(robot, **semantic, use_sim_time=True))),
    ]
