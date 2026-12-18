"""Guarded driver-goal controls for limit-aware startup IK winding."""
import json
import math
from types import SimpleNamespace as NS

import pytest
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionIK

from luggage_sim_runtime.startup_joint_target import StartupViewJointModel
from test_startup_observation import setup_launch, camera_info, APERTURE_VIEW
from test_operation_sim_driver import driver_module


JOINTS = ['elfin_joint' + str(index) for index in range(1, 7)]
# Decoded g6/g8 archival requests/replies; these are regression inputs, not
# newly observed planner success. See g8_view_goal_review/20261120/audit.json.
SEED = [1.8806, -1.7736, -1.0491, 4.4439, 1.7721, 1.8473]
G8 = [-1.53462871204448, -.8332654199009218, 1.3573986249774723,
      -3.485440589756018, 1.538302501582329, 3.1495122107223477]
G6 = [math.radians(value) for value in (272.072, 3.506, -60.382, 67.205, -88.138, -359.547)]


def goal_host(tmp_path, solution, *, seed=SEED, code=1):
    module = driver_module()
    goals, records, requests = [], {}, []
    response = GetPositionIK.Response()
    response.error_code.val = 1
    response.solution.joint_state = JointState(name=list(JOINTS), position=list(solution))
    result = module.MoveGroup.Impl.GetResultService.Response(status=4 if code == 1 else 6)
    result.result.error_code.val = code
    host = NS(launch=setup_launch(tmp_path), args=NS(run_dir=str(tmp_path)),
              extra_views={}, images={'info': camera_info()},
              joint=JointState(name=list(JOINTS), position=list(seed)), view_ik='ik', move='move',
              record=lambda name, value: records.update({name: value}),
              read_scene=lambda _: None,
              call=lambda client, request, name: (requests.append(request) or response),
              action=lambda client, goal, *args, **kwargs: (goals.append(goal) or result),
              map_session=NS(validity=lambda **kw: NS(last_integrated_stamp_ns=1)))
    return module, host, goals, records, requests, response


@pytest.mark.parametrize('solution,turns', [(G8, [1, 0, 0, 1, 0, 0]),
                                          (G6, [0, 0, 0, 0, 1, 1])])
def test_archived_winding_reaches_actual_guarded_goal(tmp_path, monkeypatch, solution, turns):
    module, host, goals, records, requests, _ = goal_host(tmp_path, solution)
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert len(requests) == len(goals) == 1
    target = [joint.position for joint in goals[0].request.goal_constraints[0].joint_constraints]
    assert target == pytest.approx([q + turn * math.tau for q, turn in zip(solution, turns)])
    assert goals[0].planning_options.planning_scene_diff.world.collision_objects
    detail = json.loads(records['startup_view_joint_selection.json'])
    assert detail['winding_turns'] == turns and detail['path_admitted'] is False
    assert detail['fk_position_residual_m'] < 1e-9
    assert detail['fk_rotation_matrix_residual'] < 1e-9
    assert max(abs(q - s) for q, s in zip(target, SEED)) < max(abs(q - s) for q, s in zip(solution, SEED))


def test_shuffled_joint_names_are_associated_before_selection(tmp_path, monkeypatch):
    module, host, goals, _, _, response = goal_host(tmp_path, G8)
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    host.joint = JointState(name=JOINTS[::-1], position=SEED[::-1])
    response.solution.joint_state = JointState(name=JOINTS[::-1], position=G8[::-1])
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    target = goals[0].request.goal_constraints[0].joint_constraints
    assert [joint.joint_name for joint in target] == JOINTS
    assert [joint.position for joint in target] == pytest.approx(
        [q + turn * math.tau for q, turn in zip(G8, [1, 0, 0, 1, 0, 0])])


@pytest.mark.parametrize('side', ['seed', 'solution'])
@pytest.mark.parametrize('damage', ['missing', 'duplicate', 'short', 'nan', 'bounds'])
def test_bad_named_state_cannot_issue_a_motion(tmp_path, side, damage):
    module, host, goals, _, requests, response = goal_host(tmp_path, G8)
    state = host.joint if side == 'seed' else response.solution.joint_state
    if damage == 'missing': state.name[0] = 'different_joint'
    elif damage == 'duplicate': state.name[0] = state.name[1]
    elif damage == 'short': state.position.pop()
    elif damage == 'nan': state.position[0] = float('nan')
    elif damage == 'bounds': state.position[0] = 7.
    with pytest.raises(ValueError, match='INITIAL_OBSERVATION_'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert not goals
    if side == 'seed' and damage != 'bounds': assert not requests


def test_changed_model_refuses_before_ik_or_movegroup(tmp_path):
    module, host, goals, _, requests, _ = goal_host(tmp_path, G8)
    (tmp_path/'robot.urdf').write_text((tmp_path/'robot.urdf').read_text() + '\n')
    with pytest.raises(ValueError, match='MODEL_IDENTITY_MISMATCH'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert not requests and not goals


@pytest.mark.parametrize('lower,upper,seed,target,expected', [
    (-2., 2., 1.9, -1.9, -1.9),  # nearest wrapped value would violate limits
    (-6.28, 6.28, 6.279, -.02, -.02 + math.tau),
    (-6.28, 6.28, math.pi, 0., 0.),  # exact tie keeps original winding
])
def test_bounds_and_ties_are_not_global_angle_wrap(tmp_path, lower, upper, seed, target, expected):
    launch = setup_launch(tmp_path)
    model = StartupViewJointModel.load(tmp_path, launch['model_sha256'])
    model.robot.joints[JOINTS[0]].update(lower=lower, upper=upper)
    start, original = [0.] * 6, [0.] * 6
    start[0], original[0] = seed, target
    selected, _ = model.select(JOINTS, JointState(name=list(JOINTS), position=start),
                               JointState(name=list(JOINTS), position=original))
    assert selected[0] == pytest.approx(expected)
    assert lower <= selected[0] <= upper


@pytest.mark.parametrize('code', [-2, -6])
def test_guarded_path_refusal_does_not_execute_an_alternate_winding(tmp_path, code):
    module, host, goals, _, requests, _ = goal_host(tmp_path, G8, code=code)
    with pytest.raises(RuntimeError, match='OBSERVE_MOVEIT'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert len(requests) == 1
    assert len(goals) == (3 if code == -2 else 1)  # existing empty-invalid-plan rule only


def test_asynchronous_joint_update_cannot_change_the_issued_ik_seed(tmp_path, monkeypatch):
    module, host, _, records, requests, response = goal_host(tmp_path, G8)
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    def call(client, request, name):
        requests.append(request)
        host.joint.position = [0.] * 6
        return response
    host.call = call
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert list(requests[0].ik_request.robot_state.joint_state.position) == SEED
    assert json.loads(records['startup_view_joint_selection.json'])['seed'] == SEED


@pytest.mark.parametrize('damage', ['continuous', 'missing_limit', 'nonfinite_limit'])
def test_unsupported_joint_contract_refuses_motion(tmp_path, damage):
    module, host, goals, _, _, _ = goal_host(tmp_path, G8)
    path = tmp_path/'robot.urdf'
    xml = path.read_text()
    if damage == 'continuous': xml = xml.replace('type="revolute"', 'type="continuous"', 1)
    elif damage == 'missing_limit': xml = xml.replace('lower="-6.28" ', '', 1)
    else: xml = xml.replace('lower="-6.28"', 'lower="nan"', 1)
    path.write_text(xml)
    import hashlib
    host.launch['model_sha256'] = hashlib.sha256((xml + (tmp_path/'robot.srdf').read_text()).encode()).hexdigest()
    with pytest.raises(ValueError, match='INITIAL_OBSERVATION_'):
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW, protect_unknown_interior=True)
    assert not goals
