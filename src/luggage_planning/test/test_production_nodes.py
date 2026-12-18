"""Resolve the production launch contract without starting any processes."""
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from luggage_planning.deploy import hardware_packing_launch, production_nodes
from luggage_planning.joint_operation import certification


def parameters(spec):
    blocks = evaluate_parameters(LaunchContext(), normalize_parameters(spec['parameters']))
    return {key: value for block in blocks for key, value in block.items()}


def test_external_map_hardware_has_only_planning_and_device_nodes(tmp_path, monkeypatch):
    monkeypatch.setattr(certification, 'EndpointModel',
                        lambda *args, **kw: SimpleNamespace(model_sha256='test'))
    monkeypatch.setattr(hardware_packing_launch, 'Node', dict)
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    observer = Path(get_package_share_directory('uld_occ_observer')) / 'config/observer.yaml'
    folder = tmp_path / 'run'
    nodes = hardware_packing_launch.packing_nodes(
        scene=str(scene), robot_xml='<robot/>', semantic_xml='<robot/>', kinematics={},
        run_dir=str(folder), observer_config=str(observer), external_map=True,
        vacuum_backend='stub', collision_margin_m=.02, vertical_collision_margin_m=.02)
    by_name = {node['name']: parameters(node) for node in nodes}
    assert len(nodes) == len(by_name)
    assert set(by_name) == {'scene_manager', 'vacuum_controller', 'motion_planner',
                            'joint_operation_prepare', 'grasp_local_check',
                            'snapshot_joint_path', 'validate_route_v2'}
    assert all(p['use_sim_time'] is False for p in by_name.values())
    assert by_name['joint_operation_prepare']['search_mode'] == 'legacy'
    assert by_name['joint_operation_prepare']['evidence_dir'] == str(folder / 'prepare')
    assert by_name['motion_planner']['operation_evidence_dir'] == str(folder / 'execution')
    assert by_name['scene_manager']['auto_sync'] is True


def test_simulated_motion_uses_the_supplied_frame_and_pose_limits():
    config = dict(scene_tf_config='/scene.yaml', robot_poses_config='/poses.yaml',
                  named_pose_duration='4', named_pose_max_vel='.5',
                  velocity_scaling='.3', acceleration_scaling='.2')
    scene, motion = production_nodes.simulation_motion_nodes(
        config, {'frame_scene_revision': 'revision'}, {'enable_joint_operation': True})
    assert parameters(scene) == dict(use_sim_time=True, scene_tf_config='/scene.yaml',
                                     frame_scene_revision='revision', world_frame='world',
                                     pickup_object_id='pickup_box')
    assert parameters(motion) == dict(
        use_sim_time=True, scene_tf_config='/scene.yaml', frame_scene_revision='revision',
        robot_poses_config='/poses.yaml', named_pose_duration=4., named_pose_max_vel=.5,
        velocity_scaling=.3, acceleration_scaling=.2, enable_legacy_interfaces=False,
        atlas_enabled=False, enable_joint_operation=True)


def test_move_group_and_validate_route_use_the_same_supplied_robot():
    robot = {'robot_description': '<robot name="site"/>'}
    semantic = {'robot_description_semantic': '<robot name="site"><group name="arm"/></robot>'}
    moveit = production_nodes.moveit_config(robot)
    group = production_nodes.move_group(moveit.to_dict(), semantic, use_sim_time=True,
                                        allow_trajectory_execution=True)
    route = production_nodes.validate_route(robot, semantic, {'use_sim_time': True})
    assert route['name'] == 'validate_route_v2'
    expected = dict(**robot, **semantic, use_sim_time=True)
    assert parameters(route) == expected
    params = parameters(group)
    assert {key: params[key] for key in expected} == expected
    assert params['moveit_manage_controllers'] is False
    assert params['allow_trajectory_execution'] is True
