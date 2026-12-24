"""Production planning node kwargs. Launchers own scheduling and device bindings."""
from launch_ros.parameter_descriptions import ParameterValue


def _planning_node(executable, name, *parameters):
    return dict(package='luggage_planning', executable=executable, name=name,
                output='screen', parameters=list(parameters))


def scene_manager(*base, **settings):
    return _planning_node('scene_manager_node.py', 'scene_manager', *base,
                          dict(world_frame='world', pickup_object_id='pickup_box', **settings))


def vacuum_controller(*parameters):
    return _planning_node('vacuum_controller_node.py', 'vacuum_controller', *parameters)


def motion_planner(*parameters):
    return _planning_node('motion_planner_node.py', 'motion_planner', *parameters)


def execution_parameters(folder):
    return dict(enable_joint_operation=True,
                operation_state_file=str(folder / 'operation_state.json'),
                operation_evidence_dir=str(folder / 'execution'))


def prepare(*base, folder, binding, options=None, overlays=()):
    settings = dict(evidence_dir=str(folder / 'prepare'),
                    **{key: ParameterValue(value, value_type=str) for key, value in binding.items()},
                    **(options or {}))
    return _planning_node('joint_operation_prepare_node.py', 'joint_operation_prepare',
                          *base, settings, *overlays)


def native_checks(common, kinematics, *, connection=None):
    grasp = [common, kinematics]
    snapshot = [common, kinematics]
    if connection is not None:
        grasp.append({})
        snapshot.append(connection)
    return [
        _planning_node('grasp_local_check_node', 'grasp_local_check', *grasp),
        _planning_node('snapshot_joint_path_node', 'snapshot_joint_path', *snapshot),
    ]


def validate_route(*parameters):
    return _planning_node('validate_route_node', 'validate_route_v2', *parameters)


def simulation_motion_nodes(config, frame, runtime):
    """The two simulation adapters supply the same resolved pose and frame settings."""
    scene = dict(use_sim_time=True, scene_tf_config=config['scene_tf_config'], **frame)
    motion = dict(scene, robot_poses_config=config['robot_poses_config'],
                  named_pose_duration=float(config['named_pose_duration']),
                  named_pose_max_vel=float(config['named_pose_max_vel']),
                  velocity_scaling=float(config['velocity_scaling']),
                  acceleration_scaling=float(config['acceleration_scaling']),
                  enable_legacy_interfaces=False)
    return scene_manager(**scene), motion_planner(motion, {'atlas_enabled': False}, runtime)


def moveit_config(robot_description):
    from moveit_configs_utils import MoveItConfigsBuilder

    config = (MoveItConfigsBuilder('S20', package_name='elfin_moveit_config')
              .trajectory_execution(file_path='config/moveit_controllers.yaml',
                                    moveit_manage_controllers=False)
              .planning_pipelines(pipelines=['ompl'])
              .to_moveit_configs())
    config.robot_description = robot_description
    return config


def configure_packing_ompl(ompl):
    """Apply the same edge checks and time parameterization after distro overlays."""
    # The entry survey can graze the rim between OMPL validity samples.
    # Check shorter edges here as well as the independent measured-step guard.
    # TOTG runs after OMPL checks the path. Its default 0.1 rad corner
    # rounding and 100 ms resampling can cut across the rim on survey moves.
    ompl.update(path_tolerance=.001, resample_dt=.01, min_angle_change=.0001)
    arm = ompl['elfin_arm']
    arm['longest_valid_segment_fraction'] = min(arm['longest_valid_segment_fraction'], .0002)


def move_group(parameters, semantic, *, use_sim_time, allow_trajectory_execution):
    return dict(package='moveit_ros_move_group', executable='move_group', name='move_group',
                output='screen', parameters=[
                    parameters, semantic,
                    dict(publish_robot_description_semantic=True,
                         allow_trajectory_execution=allow_trajectory_execution,
                         use_sim_time=use_sim_time)])
