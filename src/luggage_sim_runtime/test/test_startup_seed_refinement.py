"""Measured-seed continuity through the real guarded driver boundary."""
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from luggage_sim_runtime import startup_joint_target, startup_observation
from luggage_sim_runtime.startup_joint_target import StartupViewJointModel
from luggage_planning.motion.offline_ik import load_urdf
from test_startup_joint_target import goal_host, JOINTS, SEED
from test_startup_observation import setup_launch, APERTURE_VIEW


def reachable_host(tmp_path, monkeypatch):
    measured = [.2, -.3, .1, .25, -.15, .2]
    module, host, goals, records, requests, response = goal_host(tmp_path, measured, seed=measured)
    model = StartupViewJointModel.load(tmp_path, host.launch['model_sha256'])
    target_q = np.array(measured) + [.02, -.03, .04, -.01, .02, -.01]
    tf = model.robot.tcp(target_q, model.camera_path)
    target = PoseStamped()
    target.header.frame_id = 'world'
    target.pose.position.x, target.pose.position.y, target.pose.position.z = map(float, tf[:3, 3])
    q = Rotation.from_matrix(tf[:3, :3]).as_quat()
    (target.pose.orientation.x, target.pose.orientation.y,
     target.pose.orientation.z, target.pose.orientation.w) = map(float, q)
    monkeypatch.setattr(startup_observation, 'aperture_camera_pose', lambda *_: target)
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    return module, host, goals, records, requests, response, model, tf


@pytest.mark.parametrize('shuffled', [False, True])
def test_refined_hint_reaches_single_native_call_and_original_seed_owns_winding(tmp_path, monkeypatch, shuffled):
    module, host, goals, records, requests, response, model, target = reachable_host(tmp_path, monkeypatch)
    measured = list(host.joint.position)
    if shuffled:
        host.joint.name = list(reversed(host.joint.name))
        host.joint.position = list(reversed(host.joint.position))
    input_names = list(host.joint.name)
    def call(client, request, name):
        requests.append(request)
        response.solution.joint_state = request.ik_request.robot_state.joint_state
        host.joint.position = [0.] * 6  # Later callbacks must not replace the captured start.
        return response
    host.call = call
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert len(requests) == len(goals) == 1
    request = requests[0].ik_request
    state = request.robot_state.joint_state
    assert list(state.name) == input_names
    values = dict(zip(state.name, state.position))
    hint = [values[name] for name in JOINTS]
    assert hint != measured
    np.testing.assert_allclose(model.robot.tcp(hint, model.camera_path), target, atol=1e-6)
    assert request.avoid_collisions and request.ik_link_name == 'camera_depth_optical_frame'
    timeout = request.timeout.sec + request.timeout.nanosec * 1e-9
    assert 0 < timeout <= 10.
    assert goals[0].planning_options.planning_scene_diff.world.collision_objects
    assert json.loads(records['startup_view_joint_selection.json'])['seed'] == measured
    detail = json.loads(records['startup_view_seed_refinement.json'])
    assert detail['measured_seed'] == measured and detail['status'] == 'refined'
    assert detail['motion_authority'] is False
    assert detail['fk_position_residual_m'] <= 1e-6
    assert detail['fk_rotation_residual_rad'] <= 1e-6


def test_nonworld_camera_target_refuses_before_ik_or_motion(tmp_path, monkeypatch):
    module, host, goals, _, requests, _, _, _ = reachable_host(tmp_path, monkeypatch)
    pose = startup_observation.aperture_camera_pose(None, None)
    pose.header.frame_id = 'elfin_base_link'
    with pytest.raises(ValueError, match='IK_TARGET_FRAME_INVALID'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert not requests and not goals


def test_nonconvergence_keeps_measured_hint_without_second_ik(tmp_path, monkeypatch):
    module, host, goals, records, requests, _, _, _ = reachable_host(tmp_path, monkeypatch)
    measured = list(host.joint.position)
    monkeypatch.setattr(startup_joint_target, 'refine_to_pose', lambda *args, **kwargs: (None, {'ok': False}))
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert len(requests) == len(goals) == 1
    assert list(requests[0].ik_request.robot_state.joint_state.position) == measured
    detail = json.loads(records['startup_view_seed_refinement.json'])
    assert detail['status'] == 'not_converged' and detail['refined_seed'] is None


@pytest.mark.parametrize('damage', ['nan', 'bounds', 'wrong_pose', 'wrong_length'])
def test_invalid_claimed_refinement_refuses_before_native_ik(tmp_path, monkeypatch, damage):
    module, host, goals, _, requests, _, _, _ = reachable_host(tmp_path, monkeypatch)
    values = list(host.joint.position)
    if damage == 'nan':
        values[0] = float('nan')
    elif damage == 'bounds':
        values[0] = 100.
    elif damage == 'wrong_length':
        values.pop()
    monkeypatch.setattr(startup_joint_target, 'refine_to_pose', lambda *args, **kwargs: (values, {'ok': True}))
    with pytest.raises(ValueError, match='INITIAL_OBSERVATION_IK_SEED_'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert not requests and not goals


def test_refinement_cannot_renew_the_existing_ik_allowance(tmp_path, monkeypatch):
    module, host, goals, records, requests, _, _, _ = reachable_host(tmp_path, monkeypatch)
    clock = [100.]
    monkeypatch.setattr(startup_observation.time, 'monotonic', lambda: clock[0])
    def slow_refinement(*args):
        clock[0] += 10.1
        return None, {'status': 'not_converged', 'refined_seed': None}
    monkeypatch.setattr(StartupViewJointModel, 'refine_seed', slow_refinement)
    with pytest.raises(RuntimeError, match='IK_BUDGET_EXHAUSTED'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert not requests and not goals
    assert json.loads(records['startup_view_seed_refinement.json'])['native_ik_budget_s'] == 0


def test_refinement_time_is_subtracted_from_native_timeout(tmp_path, monkeypatch):
    module, host, _, _, requests, _, _, _ = reachable_host(tmp_path, monkeypatch)
    clock = [100.]
    monkeypatch.setattr(startup_observation.time, 'monotonic', lambda: clock[0])
    def refinement(*args):
        clock[0] += .75
        return None, {'status': 'not_converged', 'refined_seed': None, 'elapsed_s': .75}
    monkeypatch.setattr(StartupViewJointModel, 'refine_seed', refinement)
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    duration = requests[0].ik_request.timeout
    assert duration.sec + duration.nanosec * 1e-9 == pytest.approx(9.25)


@pytest.mark.parametrize('damage', ['nan_position', 'zero_quaternion', 'short_position'])
def test_bad_world_target_is_not_passed_to_solver(tmp_path, monkeypatch, damage):
    launch = setup_launch(tmp_path)
    model = StartupViewJointModel.load(tmp_path, launch['model_sha256'])
    position, quaternion = [0., 0., 0.], [0., 0., 0., 1.]
    if damage == 'nan_position':
        position[0] = float('nan')
    elif damage == 'zero_quaternion':
        quaternion = [0.] * 4
    else:
        position.pop()
    monkeypatch.setattr(startup_joint_target, 'refine_to_pose', lambda *a, **kw: pytest.fail('solver called'))
    with pytest.raises(ValueError, match='TARGET_INVALID'):
        model.refine_seed(JOINTS, JointState(name=JOINTS, position=[0.] * 6), position, quaternion)


def test_actual_robot_archived_camera_intent_has_near_start_refinement():
    # Archived G11 request data are regression inputs, not a runtime named pose.
    # G11 world coordinates predate the move of the world origin to the pedestal.
    scene = Path(__file__).parents[2] / 'luggage_description/config/diagnostics/scene_tf_deploy_update.yaml'
    robot = load_urdf(scene_tf_config=str(scene))
    import xml.etree.ElementTree as ET
    xml, semantic = ET.tostring(robot.root, encoding='unicode'), '<robot name="S20"/>'
    model = StartupViewJointModel(xml, semantic, hashlib.sha256((xml+semantic).encode()).hexdigest())
    measured = JointState(name=JOINTS, position=list(SEED))
    position = [.5172038986039812, .865014819214461, 1.303]
    quaternion = [.5000018365991786, -.49999816339407527, -.49999816339407527, .5000018365991785]
    refined, detail = model.refine_seed(JOINTS, measured, position, quaternion)
    assert refined is not None and detail['status'] == 'refined'
    assert detail['fk_position_residual_m'] <= 1e-6 and detail['fk_rotation_residual_rad'] <= 1e-6
    assert max(abs(a-b) for a, b in zip(refined, SEED)) < 2.
    assert measured.position.tolist() == SEED
