"""Same-goal bounded empty candidate search; scripted Action, durable boundaries."""
import copy,hashlib,importlib,json,os
from pathlib import Path
from types import SimpleNamespace
import pytest
from rclpy.serialization import serialize_message,deserialize_message
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject,Constraints,JointConstraint,MoveItErrorCodes,RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint, MultiDOFJointTrajectoryPoint
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.exploration_clearance import (
    COVER_PADDING_M, covered_container_object)
from luggage_sim_runtime.entry_survey import ObservationPlanInvalid
from luggage_sim_runtime.operation_motion import execute_observation_goal
from pickup_continuation_fixtures import case_archive


@pytest.fixture
def motion_case(case_archive):
    f=SimpleNamespace(archive=case_archive,clock=[0.],goals=[],deadlines=[],modes=[],records=[],raw=[])
    f.goal=MoveGroup.Goal();f.goal.request.num_planning_attempts=3
    f.goal.request.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name='elfin_joint1',position=.3)])]
    def record(name,value):
        raw=value if isinstance(value,bytes) else serialize_message(value)
        case_archive.save(str(len(f.records))+'_'+name,raw);f.records.append(name);f.raw.append(raw)
    f.record=record
    def action(client,goal,name,remaining,*,deadline):
        f.goals.append(copy.deepcopy(goal));f.deadlines.append(deadline);record(name+'_goal',goal)
        mode=f.modes.pop(0) if f.modes else 'success';f.clock[0]+=1.
        if mode=='uncertain':
            record('action_uncertain',b'controlled transport timeout');raise TimeoutError('ACTION_UNCERTAIN')
        success = mode in ('success', 'late', 'long', 'incomplete', 'unsupported',
                           'executed_joint', 'executed_multi')
        result = MoveGroup.Result()
        result.error_code.val = 1 if success else -2
        status = 4 if success else 6
        if success and client == 'move':
            planned = result.planned_trajectory
            path = planned.joint_trajectory
            path.joint_names = list(OPERATION_JOINTS)
            path.points = [JointTrajectoryPoint(positions=[q]*6, velocities=[0.]*6,
                                                accelerations=[0.]*6) for q in (0., .3)]
            path.points[-1].time_from_start.sec = 120 if mode == 'long' else 2
            if mode == 'incomplete':
                path.points[-1].velocities = []
            if mode == 'unsupported':
                planned.multi_dof_joint_trajectory.points = [MultiDOFJointTrajectoryPoint()]
            if mode == 'executed_joint':
                result.executed_trajectory.joint_trajectory = path
            if mode == 'executed_multi':
                result.executed_trajectory.multi_dof_joint_trajectory.points = [MultiDOFJointTrajectoryPoint()]
        if mode=='execution':result.error_code.val=-4
        if mode == 'start_collision':
            result.error_code.val = MoveItErrorCodes.START_STATE_IN_COLLISION
        if mode == 'planning_failed':
            result.error_code.val = MoveItErrorCodes.PLANNING_FAILED
        if mode == 'empty':
            status = 4
            result.error_code.val = MoveItErrorCodes.SUCCESS
        if mode=='partial':result.executed_trajectory.joint_trajectory.points=[JointTrajectoryPoint()]
        if mode=='multidof':result.executed_trajectory.multi_dof_joint_trajectory.points=[MultiDOFJointTrajectoryPoint()]
        if mode=='nonterminal':status=2
        if mode=='late':f.clock[0]=11.
        wrapped=MoveGroup.Impl.GetResultService.Response(status=status,result=result);record(name+'_result',wrapped)
        return wrapped
    f.host=SimpleNamespace(move='move',record=record,action=action)
    record('original_goal',f.goal)
    try:yield f
    finally:case_archive.save('motion_terminal',dict(clock=f.clock[0],deadlines=f.deadlines,
        calls=len(f.goals),remaining_modes=f.modes))


def invoke(f, **options):
    try:return execute_observation_goal(f.host,f.goal,'observe_fixture',timeout=10.,clock=lambda:f.clock[0],**options)
    except Exception as error:
        f.archive.save('motion_exception',dict(type=type(error).__name__,message=str(error)));raise


def test_first_valid_observation_candidate_uses_one_action(motion_case):
    f=motion_case;assert invoke(f).status==4 and len(f.goals)==1
    assert f.goal.request.num_planning_attempts==3 and f.goals[0].request.num_planning_attempts==1


def test_unexecuted_invalid_candidate_keeps_goal_and_original_deadline(motion_case):
    f=motion_case;f.modes=['invalid','success'];assert invoke(f).status==4
    assert len(f.goals)==2 and f.deadlines==[10.,10.]
    assert all(goal.request.goal_constraints==f.goal.request.goal_constraints for goal in f.goals)
    assert all(goal.request.num_planning_attempts==1 for goal in f.goals)


def test_all_invalid_observation_candidates_stop_at_original_attempt_count(motion_case):
    f=motion_case;f.modes=['invalid']*4
    with pytest.raises(RuntimeError,match='OBSERVE_MOVEIT:-2'):invoke(f)
    assert len(f.goals)==3 and f.modes==['invalid']


def test_terminal_unexecuted_invalid_plan_raises_skipable_typed_failure(motion_case):
    f=motion_case;f.goal.request.num_planning_attempts=1;f.modes=['invalid']
    with pytest.raises(ObservationPlanInvalid,match='OBSERVE_MOVEIT:-2:ACTION_STATUS:6') as raised:
        invoke(f)
    assert isinstance(raised.value,RuntimeError) and len(f.goals)==1


@pytest.mark.parametrize('mode',['partial','execution','nonterminal','uncertain','late'])
def test_dispatched_uncertain_or_expired_failure_stays_plain_runtime_error(motion_case,mode):
    f=motion_case;f.goal.request.num_planning_attempts=1;f.modes=[mode]
    with pytest.raises((RuntimeError,TimeoutError)) as raised:
        invoke(f)
    assert not isinstance(raised.value,ObservationPlanInvalid) and len(f.goals)==1


@pytest.mark.parametrize('mode',['execution','partial','multidof','nonterminal','uncertain','late'])
def test_execution_partial_uncertain_or_expired_observation_never_retries(motion_case,mode):
    f=motion_case;f.modes=[mode,'success']
    with pytest.raises((RuntimeError,TimeoutError)):invoke(f)
    assert len(f.goals)==1 and f.modes==['success']


@pytest.mark.parametrize('mode', ['invalid', 'start_collision'])
def test_expired_recording_cannot_dispatch_another_observation_candidate(covered, mode):
    covered.modes = [mode, 'success']

    def record(name, data):
        covered.record(name, data)
        if name == 'observation_planning_attempt.json':
            covered.clock[0] = 10.

    covered.host.record = record
    with pytest.raises(TimeoutError, match='OBSERVE_PLANNING_DEADLINE'):
        invoke(covered, admitted_scene=covered.scene)
    assert len(covered.goals) == 1 and not covered.checked


@pytest.mark.skipif(
    not os.environ.get('OBSERVATION_RETURN_REPLAY_ROOT'),
    reason='explicit full-model recorded candidate gate (历史输入缺失 / missing_historical_input)')
def test_recorded_full_model_rejection_then_native_valid_candidate_transport(case_archive):
    root=Path(os.environ['OBSERVATION_RETURN_REPLAY_ROOT']);rows=json.loads((root/'driver/manifest.json').read_text())['records']
    def read(prefix):
        row=next(r for r in rows if r['file'].startswith(prefix));raw=(root/'driver'/row['file']).read_bytes()
        assert hashlib.sha256(raw).hexdigest()==row['sha256'];module,kind=row['ros_type'].rsplit('.',1)
        return deserialize_message(raw,getattr(importlib.import_module(module),kind))
    goal=read('0108_');rejected=read('0109_');clock=[0.];calls=[]
    native=deserialize_message((root/'paired_timing01/seed_1/timed_0.cdr').read_bytes(),RobotTrajectory)
    report=json.loads((root/'paired_timing01/seed_1/result.json').read_text())
    assert report['timing'][0]['after_knot_valid']
    # Scripted execution acknowledgement only: these saved trajectories are not
    # current certified plans and are never sent to a controller by this test.
    success=MoveGroup.Impl.GetResultService.Response(status=4,result=MoveGroup.Result(
        planned_trajectory=native,executed_trajectory=native));success.result.error_code.val=1
    replies=iter((rejected,success))
    def record(name,value):case_archive.save(str(len(calls))+'_'+name,value if isinstance(value,bytes) else serialize_message(value))
    def action(client,request,name,remaining,*,deadline):
        calls.append(dict(remaining=remaining,deadline=deadline));record('goal',request)
        result=next(replies);record('result',result);clock[0]+=.25;return result
    case_archive.save('recorded_candidate_scope',dict(native_source=str(root),
        actuator='scripted acknowledgement; no native/controller execution in this transport fixture',
        native_proof='separate same-scene knot checks; continuous path and hardware qualification not established'))
    try:
        output=execute_observation_goal(SimpleNamespace(move='move',record=record,action=action),goal,
            'observe_recorded',timeout=90.,clock=lambda:clock[0])
        assert output.result.error_code.val==1 and len(calls)==2
        assert calls[1]['remaining']<calls[0]['remaining'] and calls[0]['deadline']==calls[1]['deadline']
    finally:case_archive.save('recorded_candidate_calls',calls)


@pytest.mark.parametrize('outcome', ['reject', 'recover', 'dispatch_error'])
def test_raw_guard_before_exact_dispatch(motion_case, outcome):
    f = motion_case
    accepted = []
    def check(trajectory, name, record):
        accepted.append(trajectory)
        return outcome != 'reject' and len(accepted) > 1
    f.host.uld_guard = SimpleNamespace(check=check)
    f.host.view_execution = 'trajectory'
    if outcome == 'reject':
        with pytest.raises(RuntimeError, match='ULD_PATH_COLLISION'):
            invoke(f)
        assert len(accepted) == len(f.goals) == 3
    else:
        if outcome == 'dispatch_error':
            f.modes = ['success', 'success', 'execution']
            with pytest.raises(RuntimeError, match='OBSERVE_EXECUTION_FAILED'):
                invoke(f)
        else:
            assert invoke(f).status == 4
        assert len(accepted) == 2 and len(f.goals) == 3
        assert f.goals[-1].trajectory.joint_trajectory == accepted[-1]
    assert all(g.planning_options.plan_only for g in f.goals[:len(accepted)])


@pytest.fixture
def guarded(motion_case):
    f = motion_case
    f.checked = []

    def check(trajectory, name, record):
        f.checked.append(trajectory)
        record('uld_path.json', json.dumps(dict(name=name, passed=True, samples=2,
               closest=dict(gap_m=.02), elapsed_s=.01)).encode())
        return True

    f.host.uld_guard = SimpleNamespace(check=check)
    f.host.view_execution = 'trajectory'
    return f


def attempts(f):
    return [json.loads(data) for name, data in zip(f.records, f.raw)
            if name == 'observation_planning_attempt.json']


def timed_return_v2(count):
    points = [
        JointTrajectoryPoint(
            positions=[.3 * i / (count - 1)] * 6, velocities=[0.] * 6, accelerations=[0.] * 6,
            time_from_start=Duration(sec=i // 10, nanosec=(i % 10) * 100_000_000))
        for i in range(count)]
    path = JointTrajectory(joint_names=list(OPERATION_JOINTS), points=points)
    trajectory = RobotTrajectory(joint_trajectory=path)
    return deserialize_message(serialize_message(trajectory), RobotTrajectory)


def script_return_v2(f):
    """Use the recorded CDR for each message crossing the scripted Action port."""
    f.goal = deserialize_message(f.raw[0], MoveGroup.Goal)
    f.rejected = MoveGroup.Impl.GetResultService.Response(
        status=GoalStatus.STATUS_ABORTED, result=MoveGroup.Result(
            error_code=MoveItErrorCodes(val=MoveItErrorCodes.INVALID_MOTION_PLAN),
            planned_trajectory=timed_return_v2(383)))
    timed = timed_return_v2(283)
    f.accepted = MoveGroup.Impl.GetResultService.Response(
        status=GoalStatus.STATUS_SUCCEEDED, result=MoveGroup.Result(
            error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS),
            planned_trajectory=timed, executed_trajectory=timed))
    f.replies = [f.rejected, f.accepted]
    f.remaining = []

    def action(client, goal, name, remaining, *, deadline):
        if client == f.host.move:
            action_type = MoveGroup
        else:
            assert client == f.host.view_execution
            action_type = ExecuteTrajectory
        assert isinstance(goal, action_type.Goal)
        f.record(name + '_goal', goal)
        f.goals.append(deserialize_message(f.raw[-1], action_type.Goal))
        f.deadlines.append(deadline)
        f.remaining.append(remaining)
        f.clock[0] += .25
        response_type = action_type.Impl.GetResultService.Response
        reply = f.replies.pop(0)
        assert isinstance(reply, response_type)
        f.record(name + '_result', reply)
        return deserialize_message(f.raw[-1], response_type)

    f.host.action = action
    return f


def test_return_cdr_v2_01_rejected_plan_then_timed_success(motion_case):
    """脚本模拟的执行确认只验证传输流程。No live MoveIt, controller or physics.

    Replace o_three_box_12 driver 0108/0109 with a single joint target and
    a scripted abort. Both six-joint paths use synthetic 100 ms knots, retaining
    the 383 rejected and 283 accepted point counts. No original scene, collision
    replay, paired_timing01 seed 1 TOTG output or native knot check is used.
    """
    f = script_return_v2(motion_case)
    original = copy.deepcopy(f.goal)
    result = execute_observation_goal(
        f.host, f.goal, 'observe_return', timeout=90., clock=lambda: f.clock[0])

    assert f.goal == original and original.request.num_planning_attempts == 3
    original.request.num_planning_attempts = 1
    assert f.goals == [original, original]
    assert f.deadlines == [90., 90.] and f.remaining == [90., 89.75]
    assert f.records == ['original_goal'] + [
        'observe_return_goal', 'observe_return_result', 'observation_planning_attempt.json'] * 2
    rejection = deserialize_message(f.raw[2], MoveGroup.Impl.GetResultService.Response)
    assert rejection == f.rejected
    assert len(rejection.result.planned_trajectory.joint_trajectory.points) == 383
    assert result == f.accepted
    first, second = attempts(f)
    assert [first['attempt'], second['attempt']] == [1, 2]
    assert first['max_attempts'] == second['max_attempts'] == 3
    assert [first['remaining_s'], second['remaining_s']] == [89.75, 89.5]
    assert first['status'] == GoalStatus.STATUS_ABORTED
    assert first['error_code'] == MoveItErrorCodes.INVALID_MOTION_PLAN
    assert first['joint_points_executed'] == first['multi_dof_points_executed'] == 0
    assert first['retryable_empty_invalid_plan'] and not second['retryable_empty_invalid_plan']
    assert second['status'] == GoalStatus.STATUS_SUCCEEDED
    assert second['error_code'] == MoveItErrorCodes.SUCCESS
    assert second['joint_points_executed'] == 283 and second['multi_dof_points_executed'] == 0


def test_return_cdr_v2_02_partial_invalid_plan_stops(motion_case):
    """One executed point makes the same aborted MoveGroup result terminal."""
    f = script_return_v2(motion_case)
    planned = f.rejected.result.planned_trajectory.joint_trajectory
    f.rejected.result.executed_trajectory.joint_trajectory = JointTrajectory(
        joint_names=planned.joint_names, points=planned.points[:1])
    with pytest.raises(RuntimeError, match='OBSERVE_MOVEIT:-2:ACTION_STATUS:6') as error:
        execute_observation_goal(
            f.host, f.goal, 'observe_return', timeout=90., clock=lambda: f.clock[0])
    assert not isinstance(error.value, ObservationPlanInvalid)
    assert f.replies == [f.accepted] and len(f.goals) == 1
    attempt, = attempts(f)
    assert attempt['joint_points_executed'] == 1 and not attempt['retryable_empty_invalid_plan']


@pytest.fixture
def covered(guarded):
    from test_startup_observation import observation_scene
    f = guarded
    f.scene = observation_scene()
    f.admissions = []
    f.host.static_world = SimpleNamespace(container_id='uld', admit=f.admissions.append)
    f.host.uld_guard.paths = {'tool': 'path'}
    f.host.uld_guard.arm = SimpleNamespace(tcp=lambda q, path: q)
    f.gap = .001

    def closest(poses):
        assert poses == {'tool': tuple(range(6))}
        return {'gap_m': f.gap}

    f.host.uld_guard.mesh = SimpleNamespace(closest=closest)
    return f


def test_return_cdr_v2_03_covered_retry_dispatches_only_checked_plan(covered):
    """Separate plan-only flow with the real ULD cover and a scripted clearance port."""
    f = script_return_v2(covered)
    f.accepted.result.executed_trajectory = RobotTrajectory()
    terminal = ExecuteTrajectory.Impl.GetResultService.Response(
        status=GoalStatus.STATUS_SUCCEEDED, result=ExecuteTrajectory.Result(
            error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS)))
    f.replies.append(terminal)
    result = execute_observation_goal(
        f.host, f.goal, 'observe_return', timeout=90., clock=lambda: f.clock[0],
        admitted_scene=f.scene)

    first, retry, dispatch = f.goals
    assert first.planning_options.plan_only and retry.planning_options.plan_only
    assert first.request == retry.request and retry.request.num_planning_attempts == 1
    assert first.planning_options.planning_scene_diff.world.collision_objects == [
        covered_container_object(f.scene, 'uld')]
    assert not retry.planning_options.planning_scene_diff.world.collision_objects
    rejected, accepted = attempts(f)
    assert rejected['uld_cover_fallback'] == 'START_WITHIN_ULD_PADDING'
    assert accepted['trajectory_quality']['accepted']
    assert f.checked == [dispatch.trajectory.joint_trajectory]
    assert dispatch.trajectory == f.accepted.result.planned_trajectory
    assert f.records[-3:] == ['uld_path.json', 'observe_return_dispatch_goal',
                              'observe_return_dispatch_result']
    assert f.deadlines == [90.] * 3 and f.remaining == [90., 89.75, 89.5]
    assert result == terminal


@pytest.mark.parametrize('aperture', [False, True])
def test_guarded_observe_preserves_scene_and_other_guards_on_fallback(
        covered, tmp_path, monkeypatch, aperture):
    from test_startup_observation import APERTURE_VIEW, setup_launch, unknown_interior_scene
    from test_operation_sim_driver import driver_module

    module = driver_module()
    f = covered
    host = f.host
    host.launch = setup_launch(tmp_path)
    host.extra_views, host.images, host.joint = {}, {}, f.scene.robot_state.joint_state
    host.read_scene = lambda name: SimpleNamespace(scene=f.scene)
    host.map_session = SimpleNamespace(validity=lambda **kw: SimpleNamespace(last_integrated_stamp_ns=1))
    original = copy.deepcopy(f.scene)
    expected = unknown_interior_scene(host.launch)
    extra = copy.deepcopy(expected.world.collision_objects[0])
    extra.id = 'pickup-guard'
    expected.world.collision_objects.append(extra)
    intents = []
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    monkeypatch.setattr(module, 'aperture_joint_values',
                        lambda *args, scene, **kw: intents.append(scene) or [0.]*6)
    f.modes = ['start_collision', 'success', 'success']
    module.OperationSimDriver.observe_pose(
        host, APERTURE_VIEW if aperture else 'portal_observe_sim',
        protect_unknown_interior=True, extra_collision_objects=(extra,))
    assert f.admissions == [original] and f.admissions[0] is f.scene and f.scene == original
    if aperture:
        assert intents[0].world.collision_objects == [*original.world.collision_objects, extra]
    first, retry, dispatch = f.goals
    assert first.planning_options.plan_only and retry.planning_options.plan_only
    assert first.request == retry.request and retry.request.num_planning_attempts == 1
    assert retry.planning_options.planning_scene_diff == expected
    expected.world.collision_objects.append(covered_container_object(original, 'uld'))
    assert first.planning_options.planning_scene_diff == expected
    assert f.checked == [dispatch.trajectory.joint_trajectory]
    assert len(set(f.deadlines)) == 1
    a, b = attempts(f)
    assert a['uld_cover'] and a['uld_cover_fallback'] == 'START_STATE_IN_COLLISION'
    assert not b['uld_cover'] and b['trajectory_quality']['accepted']


@pytest.mark.parametrize('mode', ['invalid', 'planning_failed', 'empty'])
def test_ambiguous_failure_can_drop_cover_at_positive_sub_padding_gap(covered, mode):
    f = covered
    f.modes = [mode, 'success', 'success']
    assert invoke(f, admitted_scene=f.scene).status == 4
    first, second = attempts(f)
    assert first['start_uld_gap_m'] == f.gap
    assert first['uld_cover_fallback'] == 'START_WITHIN_ULD_PADDING'
    assert not second['uld_cover'] and f.checked == [f.goals[-1].trajectory.joint_trajectory]
    assert f.deadlines == [10.]*3


@pytest.mark.parametrize('gap', [0., COVER_PADDING_M, .15])
def test_invalid_plan_outside_positive_padding_band_keeps_cover(covered, gap):
    f = covered
    f.gap = gap
    f.modes = ['invalid', 'success', 'success']
    assert invoke(f, admitted_scene=f.scene).status == 4
    assert f.goals[0] == f.goals[1]
    assert all(a['uld_cover'] and 'uld_cover_fallback' not in a for a in attempts(f))


def test_fallback_shares_attempt_cap_quality_and_guard(covered):
    f = covered
    f.modes = ['start_collision', 'long', 'success', 'success']
    f.host.uld_guard.check = lambda trajectory, *_: f.checked.append(trajectory) or False
    with pytest.raises(ObservationPlanInvalid, match='ULD_PATH_COLLISION'):
        invoke(f, admitted_scene=f.scene)
    first, second, third = attempts(f)
    assert first['uld_cover'] and not second['uld_cover'] and not third['uld_cover']
    assert second['trajectory_quality']['reason'] == 'EXCESSIVE_DURATION'
    assert len(f.checked) == 1 and len(f.goals) == 3 and f.modes == ['success']
    assert all(g.planning_options.plan_only for g in f.goals)


def test_one_attempt_cannot_borrow_a_fallback(covered):
    covered.goal.request.num_planning_attempts = 1
    covered.modes = ['start_collision', 'success']
    with pytest.raises(RuntimeError, match='OBSERVE_MOVEIT'):
        invoke(covered, admitted_scene=covered.scene)
    assert len(covered.goals) == 1 and 'uld_cover_fallback' not in attempts(covered)[0]


@pytest.mark.parametrize('mode', ['partial', 'multidof', 'execution', 'nonterminal', 'uncertain'])
def test_cover_never_retries_unconfirmed_or_executed_plan(covered, mode):
    covered.modes = [mode, 'success']
    with pytest.raises((RuntimeError, TimeoutError)):
        invoke(covered, admitted_scene=covered.scene)
    assert len(covered.goals) == 1 and not covered.checked


@pytest.mark.parametrize('mode', ['uncertain', 'execution'])
def test_fallback_dispatch_failure_is_terminal(covered, mode):
    covered.modes = ['start_collision', 'success', mode, 'success']
    with pytest.raises((RuntimeError, TimeoutError)):
        invoke(covered, admitted_scene=covered.scene)
    assert len(covered.goals) == 3 and covered.modes == ['success']
    assert covered.checked == [covered.goals[-1].trajectory.joint_trajectory]


def test_uld_override_conflict_cannot_replace_another_guard(covered):
    covered.goal.planning_options.planning_scene_diff.world.collision_objects = [
        CollisionObject(id='uld')]
    with pytest.raises(RuntimeError, match='NAMESPACE_ALREADY_OWNED'):
        invoke(covered, admitted_scene=covered.scene)
    assert not covered.goals


def test_quality_retry_precedes_guard_and_preserves_offsets(guarded):
    f = guarded
    f.modes = ['long', 'success', 'success']
    assert invoke(f).status == 4
    assert f.deadlines == [10.]*3
    assert f.checked == [f.goals[-1].trajectory.joint_trajectory]
    first, second = attempts(f)
    assert first['trajectory_quality']['accepted'] is False
    assert first['trajectory_quality']['reason'] == 'EXCESSIVE_DURATION'
    assert first['trajectory_quality']['metrics']['duration_s'] == 120.
    assert second['trajectory_quality']['accepted'] is True
    assert second['trajectory_quality']['metrics']['duration_s'] == 2.
    assert f.records[-5:-1] == ['observe_fixture_result', 'observation_planning_attempt.json',
                                'uld_path.json', 'observe_fixture_dispatch_goal']


@pytest.mark.parametrize('mode,reason', [('long', 'EXCESSIVE_DURATION'),
                                         ('incomplete', 'INVALID_TRAJECTORY')])
def test_refused_quality_consumes_only_original_budget(guarded, mode, reason):
    f = guarded
    f.modes = ['invalid', mode, mode, 'success']
    with pytest.raises(ObservationPlanInvalid, match='OBSERVE_TRAJECTORY_QUALITY:' + reason):
        invoke(f)
    assert not f.checked and f.modes == ['success']
    assert [a['attempt'] for a in attempts(f)] == [1, 2, 3]
    assert attempts(f)[-1]['trajectory_quality']['reason'] == reason


@pytest.mark.parametrize('mode', ['executed_joint', 'executed_multi', 'unsupported'])
def test_unexpected_guarded_plan_is_terminal(guarded, mode):
    f = guarded
    f.modes = [mode, 'success']
    with pytest.raises((RuntimeError, ValueError), match='UNEXPECTED_OBSERVATION|UNSUPPORTED_OBSERVATION'):
        invoke(f)
    assert not f.checked and f.modes == ['success']
    assert 'trajectory_quality' not in attempts(f)[0]


@pytest.mark.parametrize('passed', [False, True])
def test_guard_time_charged_before_retry_or_dispatch(guarded, passed):
    def expire(*args):
        guarded.clock[0] = 10.
        return passed
    guarded.host.uld_guard.check = expire
    with pytest.raises(TimeoutError, match='OBSERVE_PLANNING_DEADLINE'):
        invoke(guarded)
    assert len(guarded.goals) == 1


@pytest.mark.parametrize('mode', ['execution', 'uncertain'])
def test_dispatch_failure_or_transport_timeout_is_terminal(guarded, mode):
    guarded.modes = ['success', mode, 'success']
    with pytest.raises((RuntimeError, TimeoutError)) as error:
        invoke(guarded)
    assert not isinstance(error.value, ObservationPlanInvalid)
    assert len(guarded.checked) == 1 and guarded.modes == ['success']


def test_unguarded_motion_does_not_apply_return_limits(motion_case):
    motion_case.modes = ['long']
    assert invoke(motion_case).status == 4
    assert 'trajectory_quality' not in attempts(motion_case)[0]


@pytest.mark.parametrize('change', ['accepted', 'legacy', 'metric', 'reason', 'verdict',
                                    'missing_metrics', 'numeric_verdict', 'partial', 'runaway'])
def test_checked_paths_recomputes_recorded_quality(guarded, tmp_path, monkeypatch, change):
    monkeypatch.syspath_prepend(str(Path(__file__).parents[3]/'scripts/production'))
    from chain_execution import checked_paths

    f = guarded
    assert invoke(f).status == 4
    driver = tmp_path/'operation/driver'
    driver.mkdir(parents=True)
    records = []
    for i, (name, raw) in enumerate(zip(f.records, f.raw)):
        filename = f'{i:04d}_{name}.cdr'
        (driver/filename).write_bytes(raw)
        records.append(dict(file=filename))
    (driver/'manifest.json').write_text(json.dumps(dict(records=records, cycles=[])))
    dispatch = f.records.index('observe_fixture_dispatch_goal')
    path = driver/records[dispatch-2]['file']
    attempt = json.loads(path.read_bytes())
    quality = attempt['trajectory_quality']
    if change == 'legacy':
        del attempt['trajectory_quality']
    elif change == 'metric':
        quality['metrics']['max_travel_rad'] += .1
    elif change == 'reason':
        quality['reason'] = 'INVALID_TRAJECTORY'
    elif change == 'verdict':
        quality['accepted'] = False
    elif change == 'numeric_verdict':
        quality['accepted'] = 1
    elif change == 'missing_metrics':
        del quality['metrics']
    elif change == 'partial':
        attempt['joint_points_executed'] = 1
    elif change == 'runaway':
        # Even if the recorded dispatch and metrics agree with the plan,
        # the recomputed verdict must authorize the motion.
        result_path = driver/records[dispatch-3]['file']
        response = deserialize_message(result_path.read_bytes(), MoveGroup.Impl.GetResultService.Response)
        planned = response.result.planned_trajectory
        planned.joint_trajectory.points[-1].time_from_start.sec = 120
        result_path.write_bytes(serialize_message(response))
        (driver/records[dispatch]['file']).write_bytes(serialize_message(
            ExecuteTrajectory.Goal(trajectory=planned)))
        quality['metrics']['duration_s'] = 120.
    path.write_text(json.dumps(attempt))
    if change in ('accepted', 'legacy'):
        assert checked_paths(tmp_path, {}, {'boxes': []})['views'] == 1
    else:
        with pytest.raises(ValueError, match='OBSERVATION_TRAJECTORY_QUALITY_MISMATCH'):
            checked_paths(tmp_path, {}, {'boxes': []})
