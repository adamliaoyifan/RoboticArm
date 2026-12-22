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
from luggage_planning.joint_operation.trajectory_quality import (
    OBSERVATION_RETURN_QUALITY_LIMITS, validate_and_measure_trajectory_quality)
from luggage_sim_runtime.entry_survey import ObservationPlanInvalid


def execute_observation_goal(host, goal, name, *, timeout, clock=time.monotonic):
    attempts = goal.request.num_planning_attempts
    if attempts < 1:
        raise ValueError('POSITIVE_OBSERVATION_PLANNING_ATTEMPTS_REQUIRED')
    deadline = clock() + timeout
    candidate = copy.deepcopy(goal)
    candidate.request.num_planning_attempts = 1
    guard = getattr(host, 'uld_guard', None)
    if guard is not None:
        candidate.planning_options.plan_only = True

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
