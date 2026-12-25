"""Uncapped controller journals with genuine ROS action envelopes."""
from copy import deepcopy
from hashlib import sha256
import json

import pytest
from builtin_interfaces.msg import Duration
from moveit_msgs.action import ExecuteTrajectory as Move
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from chain_controller import CommandTimeline, ControllerReplay, check_observation_dispatches
from luggage_msgs.msg import RouteLegResultV2
from luggage_msgs.srv import ValidateRouteV2 as Route
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.joint_operation.motion import view_response_digest
from luggage_planning.joint_operation.preparation_profile import DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from test_newton_clock import record
from test_saturation_suffix import synthetic_scenes


def result(status=4, code=1):
    value = Move.Impl.GetResultService.Response(status=status)
    value.result.error_code.val = code
    return value


def movement(index, view=False):
    start, end = [index/10]*6, [(index+1)/10]*6
    trajectory = JointTrajectory(joint_names=list(OPERATION_JOINTS), points=[
        JointTrajectoryPoint(positions=start, velocities=[0.]*6, accelerations=[0.]*6),
        JointTrajectoryPoint(positions=end, velocities=[0.]*6, accelerations=[0.]*6, time_from_start=Duration(sec=1))])
    goal = Move.Goal()
    goal.trajectory.joint_trajectory = deepcopy(trajectory)
    admission = dict(native_validation_id='a'*64, scene_sha256='b'*64, index=index)
    verdict = dict(admission, accepted=True, reason='NATIVE_SUFFIX_CHECKED')
    admission.update(plan_digest='p'*64, certificate_id='c'*64)
    outcome = dict(terminal=True, submitted=True, success=True, attempt=0, reason='CONTROLLER_SUCCEEDED')
    if view:
        for point in trajectory.points:
            point.velocities = [.05]*6
        goal.trajectory.joint_trajectory = deepcopy(trajectory)
        knots = tuple(JointKnot(p.positions, p.velocities, p.accelerations, (),
                                p.time_from_start.sec*10**9 + p.time_from_start.nanosec) for p in trajectory.points)
        view_leg = OperationLeg('post_place_explore', 'retreat', 'trial:explore:view', 'scene', 15,
                                OPERATION_JOINTS, knots)
        leg = _wire_leg(view_leg)
        leg.load_state_index = 0
        scene = PlanningScene()
        key = dict(request_id=view_leg.trajectory_request_id,
                   route_digest=sha256(json.dumps(view_leg.trajectory_record(), sort_keys=True).encode()).hexdigest(),
                   scene_digest=sha256(serialize_message(scene)).hexdigest())
        velocity, acceleration = cartesian_joint_limits(
            DEFAULT_VELOCITY_SCALE, DEFAULT_ACCELERATION_SCALE, use_sim_time=True)
        request = Route.Request(**key, scene_revision='scene', legs=[leg], load_state_scenes=[scene],
                                joint_velocity_limits=[velocity]*6, joint_acceleration_limits=[acceleration]*6,
                                max_sample_dt_ns=float(MAX_CERT_SAMPLE_DT_NS), max_sample_step_m=.01,
                                distance_stride=2**30, budget_s=1.)
        checked = RouteLegResultV2(edge_id=leg.edge_id, valid=True, n_samples=leg.n_samples,
                                   first_invalid_sample=leg.n_samples, distance_queries=1,
                                   min_distance_m=[.1]+[float('nan')]*(leg.n_samples-1),
                                   collision_time_ns=1., distance_time_ns=1., leg_time_ns=3.)
        response = Route.Response(**key, leg_results=[checked], all_valid=True, model_sha256='m'*64,
                                  service_time_ns=4.)
        admission = dict(route_digest=request.route_digest, scene_digest=request.scene_digest,
                         robot_state_stamp_ns=view_leg.robot_state_stamp_ns,
                         native_validation_id=view_response_digest(response))
        events = [('explore_native_request', request), ('explore_native_response', response),
                  ('observation_motion_goal', goal), ('observation_motion_admission.json', admission)]
    else:
        outcome['index'] = index
        events = [('native_suffix_verdict.json', verdict), ('motion_goal', goal), ('motion_admission', admission)]
    begin = (2*index+1)*10**9
    finish = begin + 10**9
    ack = dict(accepted=True, goal_uuid=[index+1]*16)
    if view:
        ack.update(send_begin_monotonic_ns=begin+2, send_return_monotonic_ns=begin+3)
    events.extend([
        ('motion_measured_joints', dict(q=start, expected=start[:], stamp_ns=begin, clock_ns=begin, tolerance_rad=.01)),
        ('motion_dispatch.json', dict(joint_names=list(OPERATION_JOINTS), planned_duration_ns=10**9,
                                      deadline_monotonic_s=60., monotonic_ns=begin)),
        ('motion_acceptance', ack),
        ('motion_terminal', result()),
        ('motion_measured_joints', dict(q=end, expected=end[:], stamp_ns=finish, clock_ns=finish, tolerance_rad=.01)),
        ('explore_motion_outcome.json' if view else 'strict_motion_outcome.json', outcome)])
    return trajectory, events


def journal(root, view=True):
    from test_saturation_suffix import native_records

    folder = root/'operation/execution/box'
    folder.mkdir(parents=True)
    records = [movement(index)[1] for index in range(6)]
    plan = native_records(folder.parents[1], records)
    if view:
        events = movement(6, view=True)[1]
        events[1][1].model_sha256 = plan.model_sha256
        events[3][1]['native_validation_id'] = view_response_digest(events[1][1])
        events.insert(0, ('explore_proposal.json', dict(view='view')))
        records.append(events)
    return folder, plan, records


def refresh():
    return [('execution_capture_timing.json', dict(map_revision=2)),
            ('explore_refresh_scene.cdr', b'fresh')]


def with_sources(events):
    outcomes = [value for kind, value in events if kind == 'strict_motion_outcome.json']
    if outcomes:
        index = outcomes[-1]['index']

        def source(equal=True):
            return 'current_source_verdict.json', dict(policy='lifecycle_and_world', source_admitted=True,
                                                       checked_revision=7, current_revision=7, world_equal=equal)

        def capture():
            return 'execution_capture_timing.json', dict(map_revision=7)

        events = list(events)
        if index in (0, 2, 5) and not any(name == 'barrier_validation_attempt.json' for name, _ in events):
            validation = []
            for name, value in events:
                if name in ('request', 'response', 'native_witness_reuse.json', 'native_suffix_verdict.json'):
                    validation.append((name, deepcopy(value)))
                if name == 'native_suffix_verdict.json':
                    break
            events[:0] = [*validation, ('barrier_validation_attempt.json', dict(
                index=index, attempt=0, accepted=True, reason='NATIVE_SUFFIX_CHECKED', retryable_source_change=False))]

        checked = [capture()] if index == 0 else []
        start = 0
        for i, (kind, result) in enumerate(events):
            if kind not in ('strict_motion_outcome.json', 'barrier_validation_attempt.json'):
                continue
            reason = result.get('reason')
            refused = reason == 'CURRENT_SOURCE_REFUSED'
            if kind == 'strict_motion_outcome.json':
                checked.append(source(not refused))
            attempt = events[start:i]
            if not refused:
                native = dict(attempt).get('native_suffix_verdict.json', {})
                checked.extend((capture(), source(native.get('reason') != 'CERTIFICATE_OR_SOURCE_NOT_CURRENT')))
            for name, value in attempt:
                if name == 'native_suffix_verdict.json':
                    if value['reason'] != 'CERTIFICATE_OR_SOURCE_NOT_CURRENT':
                        checked.append(source(value['reason'] != 'CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION'))
                    value = dict(value, map_revision=value.get('map_revision', 7))
                checked.append((name, value))
                if name == 'motion_admission':
                    checked.append(source(reason != 'CURRENT_SOURCE_CHANGED'))
            checked.append((kind, result))
            if kind == 'strict_motion_outcome.json' and not result['success']:
                checked.append(capture())
            start = i + 1
        return checked + events[start:]

    revision = 1
    checked = []
    for i, (kind, value) in enumerate(events):
        if kind == 'execution_capture_timing.json':
            revision = value['map_revision']
        verdict = dict(policy='lifecycle_and_world', source_admitted=True,
                       checked_revision=revision, current_revision=revision)
        if kind == 'observation_motion_goal':
            checked.append(('current_source_verdict.json', dict(verdict, world_equal=True)))
        if kind == 'explore_motion_outcome.json' and value['reason'] == 'CURRENT_SOURCE_REFUSED':
            checked.append(('current_source_verdict.json', dict(verdict, world_equal=False)))
        checked.append((kind, value))
        if kind == 'observation_motion_admission.json':
            changed = i+1 < len(events) and events[i+1][0] == 'explore_motion_outcome.json' and (
                events[i+1][1]['reason'] == 'CURRENT_SOURCE_CHANGED')
            checked.append(('current_source_verdict.json', dict(verdict, world_equal=not changed)))
    return checked


def save(path, groups, *, sources=True):
    rows = []
    for i, events in enumerate(groups):
        if sources:
            events = with_sources(events)
        for j, (kind, value) in enumerate(events):
            body = json.dumps(value).encode() if isinstance(value, dict) else value
            row = record(path, f'{len(rows):05d}_{kind}.gz', body)
            row['monotonic_ns'] = (2*i+1)*10**9 + 10*(j - (len(events)-5))
            if kind == 'motion_dispatch.json':
                row['written_monotonic_ns'] = row['monotonic_ns'] + 1
            rows.append(row)
    return rows


@pytest.mark.parametrize('view', [False, True])
@pytest.mark.parametrize('fault', ['none', 'aborted', 'cancelled', 'code', 'swapped', 'timing', 'winding',
                                   'admission', 'missing_goal', 'extra_dispatch', 'missing_result', 'denied',
                                   'uuid', 'wrong_names', 'duration', 'dispatch_after_terminal', 'late',
                                   'goal_tail', 'result_tail', 'unsuccessful', 'unsubmitted', 'stale',
                                   'early_feedback', 'wrong_joint', 'false_tolerance', 'physical', 'truncated'])
def test_rehashed_controller_records(tmp_path, view, fault, synthetic_scenes):
    from rclpy.serialization import serialize_message

    folder, plan, groups = journal(tmp_path, view)
    actions = groups[-1]
    goal, admission, initial, dispatch, accepted, terminal, measured, outcome = [x[1] for x in actions[-8:]]
    if fault in ('aborted', 'cancelled'):
        terminal.status = 6 if fault == 'aborted' else 5
    if fault == 'code':
        terminal.result.error_code.val = -1
    if fault == 'swapped':
        actions[-8] = (actions[-8][0], groups[0][-8][1])
    if fault == 'timing':
        goal.trajectory.joint_trajectory.points[-1].time_from_start.nanosec = 1
    if fault == 'winding':
        goal.trajectory.joint_trajectory.points[-1].positions[0] += 6.283185307179586
    if fault == 'admission':
        admission['route_digest' if view else 'certificate_id'] = '0'*64
    if fault == 'missing_goal':
        actions.pop(-8)
    if fault == 'extra_dispatch':
        actions.insert(-5, actions[-5])
    if fault == 'missing_result':
        actions.pop(-3)
    if fault == 'denied':
        accepted['accepted'] = False
    if fault == 'uuid':
        accepted['goal_uuid'] = [1]*16
    if fault == 'wrong_names':
        dispatch['joint_names'].reverse()
    if fault == 'duration':
        dispatch['planned_duration_ns'] -= 1
    if fault == 'dispatch_after_terminal':
        dispatch['monotonic_ns'] += 5
    if fault == 'late':
        dispatch['deadline_monotonic_s'] = 1.
    if fault in ('goal_tail', 'result_tail'):
        idx = -8 if fault == 'goal_tail' else -3
        actions[idx] = (actions[idx][0], serialize_message(actions[idx][1])+b'x')
    if fault == 'unsuccessful':
        outcome['success'] = False
    if fault == 'unsubmitted':
        outcome['submitted'] = False
    if fault == 'stale':
        initial['stamp_ns'] -= 10**9 + 1
    if fault == 'early_feedback':
        measured['stamp_ns'] -= 1
    if fault == 'wrong_joint':
        measured['q'][2] += .02
    if fault == 'false_tolerance':
        measured['tolerance_rad'] = .2

    rows = save(folder, groups)

    def replay():
        audit = ControllerReplay({})
        audit.verify(folder, plan, rows)
        for i in range(len(groups)):
            for j in (0, 1):
                q = [(i+j)/10]*6
                if (i, j) == (3, 1):
                    if fault == 'physical':
                        q[0] += 1e-6
                    if fault == 'truncated':
                        continue
                audit.step(dict(sim_ns=(2*i+j+1)*10**9, q=q))
        audit.finish()

    if fault == 'none':
        replay()
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            replay()


@pytest.mark.parametrize('fault', ['none', 'submitted', 'wrong_attempt', 'orphan', 'other_index', 'stopped'])
def test_source_retry_never_authorizes_an_extra_dispatch(tmp_path, fault, synthetic_scenes):
    folder, plan, groups = journal(tmp_path, False)
    retry = deepcopy(groups[2][1:6])
    retry.append(('strict_motion_outcome.json', dict(index=2, terminal=True, submitted=False,
                                                    success=False, attempt=0, reason='CURRENT_SOURCE_CHANGED')))
    groups[2][-1][1]['attempt'] = 1
    if fault == 'submitted':
        retry[-1][1]['submitted'] = True
    if fault == 'wrong_attempt':
        groups[2][-1][1]['attempt'] = 2
    if fault == 'orphan':
        retry.pop()
    if fault == 'other_index':
        retry[-1][1]['index'] = 3
    if fault == 'stopped':
        retry.insert(-1, ('motion_stop_requested', dict(reason='STOP')))
    groups[2][1:1] = retry
    rows = save(folder, groups)
    if fault == 'none':
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('fault', ['none', 'abort', 'code', 'missing', 'orphan', 'pose', 'late', 'duplicate'])
def test_return_action_needs_a_successful_controller_result(tmp_path, fault):
    terminal = result(6 if fault == 'abort' else 4, -1 if fault == 'code' else 1)
    sent = record(tmp_path, '0050_observe_pick_dispatch_goal.cdr', Move.Goal())
    reply = record(tmp_path, '0051_observe_pick_dispatch_result.cdr', terminal)
    sent.update(wall_monotonic=5.)
    reply.update(wall_monotonic=8. if fault == 'late' else 6.)
    rows = [sent, reply]
    if fault == 'missing':
        rows.pop()
    if fault == 'orphan':
        rows.pop(0)
    if fault == 'duplicate':
        rows.append(reply)
    facts = dict(records=rows, cycles=[dict(begin=1., end=10.), {}],
                 stages=[dict(stage='return_pick_ready', outcome='pass', begin=4., elapsed_s=3.)])
    if fault == 'none':
        check_observation_dispatches(tmp_path, facts, 'pick')
    else:
        with pytest.raises(ValueError, match='OBSERVATION_|CONTROLLER_'):
            check_observation_dispatches(tmp_path, facts, 'other' if fault == 'pose' else 'pick')


@pytest.mark.parametrize('period_ms', [5, 10])
@pytest.mark.parametrize('fault', ['none', 'interior', 'hold', 'early', 'late', 'short', 'mutated', 'missed',
                                   'truncated', 'overlap', 'clock', 'idle'])
def test_issued_spline_and_stationary_gaps(tmp_path, period_ms, fault):
    goal = Move.Goal()
    path = goal.trajectory.joint_trajectory
    path.joint_names = list(OPERATION_JOINTS)
    for offset in (0, 1):
        path.points.append(JointTrajectoryPoint(
            positions=[float(offset)]*6, velocities=[0.]*6, accelerations=[0.]*6,
            time_from_start=Duration(nanosec=40_000_000*offset)))
    if fault == 'mutated':
        path.points[0].accelerations[2] = .1
    action = record(tmp_path, '00002_motion_goal.gz', goal)
    start, end = 30, 80
    if fault == 'early':
        start = 60
    if fault == 'late':
        end = 70
    if fault == 'short':
        end = 50
    spans = [(start, end, tmp_path, action)]
    if fault == 'overlap':
        spans *= 2
    if fault == 'missed':
        spans.clear()
    positions = [0., 0., 0., 0., .103515625, .5, .896484375, 1., 1.]
    if fault == 'interior':
        positions[5] += .001
    if fault == 'hold':
        positions[-1] -= .001
    if fault == 'idle':
        positions[1] += .001
    if fault == 'truncated':
        positions = positions[:7]

    def run():
        audit = CommandTimeline(spans, [0.]*6)
        audit.step(dict(seq=1, q=[0.]*6))
        for i, position in enumerate(positions, 1):
            stamp = i*10
            seq = stamp//period_ms + 1
            if period_ms == 5:
                audit.step(dict(seq=seq-1, received_ns=stamp-5))
            if fault == 'clock' and stamp == 50:
                stamp = 40
            audit.step(dict(seq=seq, received_ns=stamp, target=[position]*6))
        audit.finish()

    if fault == 'none':
        run()
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            run()
