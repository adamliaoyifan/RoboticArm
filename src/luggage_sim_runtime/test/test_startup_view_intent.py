"""Policy controls use independent masks; driver controls retain native authority."""
from types import SimpleNamespace as NS
import json

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped

from luggage_sim_runtime import startup_view_intent as intent
from luggage_sim_runtime.operation_initialization import InitializationContext
from luggage_sim_runtime.startup_view_inputs import UnsupportedPrediction


@pytest.mark.parametrize('sensors,policy,context,reason', [
    (['rgbd'], 'observed-only', InitializationContext(1, object()), 'not_explicit_lidar_or_rgbd_lidar'),
    (['lidar'], 'observed-only', InitializationContext(1, object()), None),
    (['rgbd','lidar'], 'declared-empty', InitializationContext(None), 'not_observed_only'),
    (['rgbd','lidar'], 'observed-only', InitializationContext(1), 'no_complete_pre_view_snapshot'),
    (['lidar','rgbd'], 'observed-only', InitializationContext(1, object()), None),
])
def test_source_selection_and_snapshot_are_explicit(sensors, policy, context, reason):
    assert intent.adaptive_reason({'observer_inputs':{'integrated_sensors':sensors}}, policy, context) == reason


def policy_fixture(monkeypatch, *, masks, failed=()):
    calls = []
    class Inputs:
        corners = np.array([[0,-1,-1],[0,1,-1],[0,1,1],[0,-1,1]], dtype=float)
        axes = np.eye(3)
        floor = np.array([True,True,True,False,False,False])
        record = {'keys':list(range(6)), 'prediction_only':True}
        def __init__(self, *args, **kwargs):
            pass
        def visibility(self, q):
            return np.array(masks[int(q[0])], dtype=bool)
    def refine(*args):
        index = len(calls)
        calls.append(args)
        return (None if index in failed else (index,0,0,0,0,0)), {'status':'not_converged' if index in failed else 'refined'}
    monkeypatch.setattr(intent, 'StartupViewInputs', Inputs)
    monkeypatch.setattr(intent, 'refine', refine)
    monkeypatch.setattr(intent, 'named_positions', lambda *args: (0,0,0,0,0,0))
    pose = PoseStamped()
    pose.header.frame_id = 'world'
    pose.pose.position.x = 2.
    pose.pose.orientation.w = 1.
    return dict(launch={'observer_inputs':{'integrated_sensors':['rgbd','lidar']}},
        policy='observed-only', context=InitializationContext(1, object()), scene=object(),
        model=object(), intrinsics=object(), joint_names=(), measured=object(),
        baseline=pose, deadline=10., clock=lambda:0.), calls


def test_floor_improvement_with_upper_loss_keeps_baseline(monkeypatch):
    args, calls = policy_fixture(monkeypatch, masks=[
        [1,0,0,1,1,0], [1,1,0,0,0,0], [1,0,0,0,0,0], [1,0,0,1,1,0]])
    pose, q, _, detail = intent.select_startup_intent(**args)
    assert detail['selected'] == 'baseline' and q[0] == 0
    assert len(calls) == 4 and detail['candidates'][1]['lost'] == 2
    assert pose is args['baseline'] or pose == args['baseline']


def test_paired_gain_selects_one_input_derived_intent(monkeypatch):
    args, calls = policy_fixture(monkeypatch, masks=[
        [1,0,0,1,1,0], [1,1,0,1,0,0], [1,1,1,1,0,0], [1,1,0,1,0,0]])
    pose, q, _, detail = intent.select_startup_intent(**args)
    assert detail['selected'] == 'half_plus_center_aim' and q[0] == 2
    assert len(calls) == 4
    assert [pose.pose.position.x,pose.pose.position.y,pose.pose.position.z] == [1.,.5,0.]
    assert detail['motion_authority'] is False
    assert detail['actual_observation_gain'] == 'not_evaluated'


@pytest.mark.parametrize('failed',[(0,),(1,2,3)])
def test_nonconvergence_is_not_a_reachability_gate(monkeypatch, failed):
    args, calls = policy_fixture(monkeypatch, masks=[[1,0,0,1,1,0]]*4, failed=failed)
    _, q, _, detail = intent.select_startup_intent(**args)
    assert detail['selected'] == 'baseline'
    assert len(calls) == (1 if 0 in failed else 4)
    if 0 in failed:
        assert q is None


def test_unsupported_optional_model_keeps_baseline_but_bad_identity_refuses(monkeypatch):
    args, calls = policy_fixture(monkeypatch, masks=[[1,0,0,1,1,0]]*4)
    def unsupported(*args, **kwargs):
        raise UnsupportedPrediction('no_lidar_frame')
    monkeypatch.setattr(intent, 'StartupViewInputs', unsupported)
    _, _, _, detail = intent.select_startup_intent(**args)
    assert detail['baseline_reason'] == 'no_lidar_frame' and len(calls) == 1
    def corrupt(*args, **kwargs):
        raise ValueError('STARTUP_VIEW_SNAPSHOT_IDENTITY_MISMATCH')
    monkeypatch.setattr(intent, 'StartupViewInputs', corrupt)
    with pytest.raises(ValueError, match='IDENTITY_MISMATCH'):
        intent.select_startup_intent(**args)
    assert len(calls) == 1


def test_prediction_exhaustion_cannot_start_another_refinement(monkeypatch):
    args, calls = policy_fixture(monkeypatch, masks=[[1,0,0,1,1,0]]*4)
    clock = [0.]
    args['clock'] = lambda:clock[0]
    records = []
    args['record'] = lambda detail:records.append(json.loads(json.dumps(detail)))
    def slow(*args):
        clock[0] = 11.
        return np.ones(6, dtype=bool)
    monkeypatch.setattr(intent.StartupViewInputs, 'visibility', slow)
    with pytest.raises(RuntimeError, match='IK_BUDGET_EXHAUSTED'):
        intent.select_startup_intent(**args)
    assert len(calls) == 1 and records[-1]['status'] == 'budget_exhausted'


@pytest.mark.parametrize('native_ok,guard_ok', [(True,True),(False,True),(True,False)])
def test_selected_intent_still_has_one_native_ik_and_existing_guard(tmp_path, monkeypatch, native_ok, guard_ok):
    from luggage_sim_runtime import startup_observation
    from test_startup_joint_target import goal_host, JOINTS, SEED
    from test_startup_observation import APERTURE_VIEW
    module, host, goals, records, requests, response = goal_host(tmp_path, SEED, code=1 if guard_ok else -6)
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    host.args.map_initialization = 'observed-only'
    host.launch['observer_inputs'] = dict(integrated_sensors=['rgbd','lidar'])
    scene, snapshot = object(), object()
    reads = []
    def read(name):
        reads.append(name)
        return NS(scene=scene)
    host.read_scene = read
    selected = []
    def choose(**kwargs):
        assert kwargs['context'].snapshot is snapshot and kwargs['scene'] is scene
        assert list(kwargs['measured'].position) == SEED and len(reads) == 1
        selected.append(kwargs)
        return kwargs['baseline'], tuple(SEED), {'status':'refined'}, {}
    monkeypatch.setattr(startup_observation, 'select_startup_intent', choose)
    response.error_code.val = 1 if native_ok else -31
    if not native_ok or not guard_ok:
        with pytest.raises(RuntimeError):
            module.OperationSimDriver.observe_pose(host, APERTURE_VIEW,
                protect_unknown_interior=True, initialization=InitializationContext(1,snapshot))
    else:
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW,
            protect_unknown_interior=True, initialization=InitializationContext(1,snapshot))
    assert len(selected) == len(requests) == 1
    assert len(goals) == int(native_ok)
    if goals:
        assert goals[0].planning_options.planning_scene_diff.world.collision_objects
        # Existing observation executor submits one planning attempt per action;
        # its explicit INVALID_MOTION_PLAN handling is independently tested.
        assert goals[0].request.num_planning_attempts == 1


def camera_boundary_host(tmp_path, monkeypatch, distortion):
    from moveit_msgs.msg import PlanningScene
    from luggage_sim_runtime.startup_joint_target import StartupViewJointModel
    from test_startup_joint_target import goal_host, SEED
    from test_startup_view_inputs import input_fixture

    model_dir, input_dir = tmp_path/'model', tmp_path/'inputs'
    model_dir.mkdir()
    input_dir.mkdir()
    module, host, goals, records, requests, _ = goal_host(model_dir, SEED)
    launch, context, _, _, info = input_fixture(input_dir)
    host.launch.update({key: value for key, value in launch.items() if key != 'resolved'})
    host.launch['resolved'].update(launch['resolved'])
    host.launch['observer_inputs'] = dict(integrated_sensors=['rgbd', 'lidar'])
    host.args.map_initialization = 'observed-only'
    host.images['info'] = info
    info.d = distortion
    host.read_scene = lambda _: NS(scene=PlanningScene())
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    # Isolate input admission from numeric IK convergence. Native request and
    # guarded action still pass through the actual driver boundary below.
    monkeypatch.setattr(StartupViewJointModel, 'refine_seed', lambda *args:
        (None, dict(status='not_converged', elapsed_s=0.)))
    return module, host, goals, records, requests, context


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_malformed_camera_cannot_reach_native_ik_or_motion(tmp_path, monkeypatch, value):
    from test_startup_observation import APERTURE_VIEW

    module, host, goals, _, requests, context = camera_boundary_host(tmp_path, monkeypatch, [value])
    error = None
    try:
        module.OperationSimDriver.observe_pose(host, APERTURE_VIEW,
            protect_unknown_interior=True, initialization=context)
    except ValueError as exc:
        error = exc
    print(json.dumps(dict(distortion=str(value), ik_requests=len(requests),
        actions=len(goals), error=str(error))))
    assert not requests and not goals
    assert error is not None and str(error) == 'STARTUP_VIEW_INVALID_INTRINSICS'


def test_finite_unsupported_distortion_keeps_one_guarded_baseline_motion(tmp_path, monkeypatch):
    from test_startup_observation import APERTURE_VIEW

    module, host, goals, records, requests, context = camera_boundary_host(tmp_path, monkeypatch, [.01])
    module.OperationSimDriver.observe_pose(host, APERTURE_VIEW,
        protect_unknown_interior=True, initialization=context)
    assert len(requests) == len(goals) == 1
    assert goals[0].planning_options.planning_scene_diff.world.collision_objects
    detail = json.loads(records['startup_view_intent.json'])
    assert detail['selected'] == 'baseline'
    assert detail['baseline_reason'] == 'non_pinhole_optical_model'
