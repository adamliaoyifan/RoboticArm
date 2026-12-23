"""Bounded candidate search for the diagnostic's empty site-view motion.

Never retry partial execution, execution errors or uncertain Action transport.
"""
import copy
from dataclasses import asdict
import json
import time

from action_msgs.msg import GoalStatus
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.exploration_clearance import (
    COVER_PADDING_M, covered_container_object)
from luggage_planning.joint_operation.trajectory_quality import (
    OBSERVATION_RETURN_QUALITY_LIMITS, validate_and_measure_trajectory_quality)
from luggage_sim_runtime.entry_survey import ObservationPlanInvalid
from luggage_sim_runtime.startup_joint_target import named_positions


def _cover_fallback(guard, scene, wrapped, attempt):
    """Called only for an unexecuted proposal with another attempt available."""
    code = wrapped.result.error_code.val
    aborted = wrapped.status == GoalStatus.STATUS_ABORTED
    if aborted and code == MoveItErrorCodes.START_STATE_IN_COLLISION:
        return 'START_STATE_IN_COLLISION'

    planned = wrapped.result.planned_trajectory
    no_path = not planned.joint_trajectory.points and not planned.multi_dof_joint_trajectory.points
    invalid = aborted and code == MoveItErrorCodes.INVALID_MOTION_PLAN
    empty_plan = no_path and (
        (aborted and code == MoveItErrorCodes.PLANNING_FAILED)
        or (wrapped.status == GoalStatus.STATUS_SUCCEEDED and code == MoveItErrorCodes.SUCCESS))
    if not (invalid or empty_plan):
        return None

    # An ambiguous planning failure alone doesn't implicate the cover. Measure
    # the admitted start against the guard's execution mesh before removing it.
    q = named_positions(scene.robot_state.joint_state, OPERATION_JOINTS)
    poses = {link: guard.arm.tcp(q, path) for link, path in guard.paths.items()}
    gap = guard.mesh.closest(poses)['gap_m']
    attempt['start_uld_gap_m'] = gap
    return 'START_WITHIN_ULD_PADDING' if 0 < gap < COVER_PADDING_M else None


def execute_observation_goal(host, goal, name, *, timeout, admitted_scene=None, clock=time.monotonic):
    attempts = goal.request.num_planning_attempts
    if attempts < 1:
        raise ValueError('POSITIVE_OBSERVATION_PLANNING_ATTEMPTS_REQUIRED')
    deadline = clock() + timeout
    original = copy.deepcopy(goal)
    original.request.num_planning_attempts = 1
    guard = getattr(host, 'uld_guard', None)
    if guard is not None:
        original.planning_options.plan_only = True
    candidate = original
    if guard is not None and admitted_scene is not None:
        # Keep the other view obstacles and plan-only mode on both proposals.
        # Switching back to the original removes only the ULD override.
        diff = original.planning_options.planning_scene_diff
        diff.is_diff = True
        diff.robot_state.is_diff = True
        container_id = host.static_world.container_id
        if any(obj.id == container_id for obj in diff.world.collision_objects):
            raise RuntimeError('CONTAINER_VIEW_GUARD_NAMESPACE_ALREADY_OWNED')
        candidate = copy.deepcopy(original)
        candidate.planning_options.planning_scene_diff.world.collision_objects.append(
            covered_container_object(admitted_scene, container_id))

    def remaining():
        budget = deadline - clock()
        if budget <= 0:
            raise TimeoutError('OBSERVE_PLANNING_DEADLINE')
        return budget

    for index in range(attempts):
        wrapped = host.action(host.move, candidate, name, remaining(), deadline=deadline)
        result = wrapped.result
        code = result.error_code.val
        executed = result.executed_trajectory
        empty = not executed.joint_trajectory.points and not executed.multi_dof_joint_trajectory.points
        success = wrapped.status == GoalStatus.STATUS_SUCCEEDED and code == MoveItErrorCodes.SUCCESS
        retry = (empty and wrapped.status == GoalStatus.STATUS_ABORTED
                 and code == MoveItErrorCodes.INVALID_MOTION_PLAN)
        attempt = dict(attempt=index+1, max_attempts=attempts, status=wrapped.status, error_code=code,
                       joint_points_executed=len(executed.joint_trajectory.points),
                       multi_dof_points_executed=len(executed.multi_dof_joint_trajectory.points),
                       retryable_empty_invalid_plan=retry)
        covered = candidate is not original
        if guard is not None:
            attempt['uld_cover'] = covered
        fallback = None
        if covered and empty and index + 1 < attempts:
            fallback = _cover_fallback(guard, admitted_scene, wrapped, attempt)
            if fallback:
                attempt['uld_cover_fallback'] = fallback
        quality = None
        if guard is not None and success and empty:
            planned = result.planned_trajectory
            if not planned.multi_dof_joint_trajectory.points:
                quality = validate_and_measure_trajectory_quality(
                    planned.joint_trajectory, canonical_joints=OPERATION_JOINTS,
                    limits=OBSERVATION_RETURN_QUALITY_LIMITS)
                attempt['trajectory_quality'] = asdict(quality)
        attempt['remaining_s'] = max(0., deadline-clock())
        host.record('observation_planning_attempt.json', json.dumps(attempt, allow_nan=False).encode())
        remaining()

        if fallback:
            candidate = original
            continue
        if not success:
            if retry and index + 1 < attempts:
                continue
            failure = f'OBSERVE_MOVEIT:{code}:ACTION_STATUS:{wrapped.status}'
            raise (ObservationPlanInvalid if retry else RuntimeError)(failure)
        if guard is None:
            return wrapped
        if not empty:
            raise RuntimeError('UNEXPECTED_OBSERVATION_EXECUTION')
        if quality is None:
            raise ValueError('UNSUPPORTED_OBSERVATION_TRAJECTORY')
        if not quality.accepted:
            if index + 1 < attempts:
                continue
            raise ObservationPlanInvalid('OBSERVE_TRAJECTORY_QUALITY:' + quality.reason)
        passed = guard.check(planned.joint_trajectory, name, host.record)
        budget = remaining()
        if not passed:
            if index + 1 < attempts:
                continue
            raise ObservationPlanInvalid('ULD_PATH_COLLISION:' + name)

        terminal = host.action(host.view_execution, ExecuteTrajectory.Goal(trajectory=planned),
                               name+'_dispatch', budget, deadline=deadline)
        if (terminal.status != GoalStatus.STATUS_SUCCEEDED
                or terminal.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError('OBSERVE_EXECUTION_FAILED:' + str(terminal.result.error_code.val))
        return terminal
