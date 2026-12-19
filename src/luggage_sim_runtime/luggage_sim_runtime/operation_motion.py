"""Bounded candidate search for the diagnostic's empty site-view motion.

MoveGroup still validates and executes each candidate. A terminal invalid plan
with no executed trajectory consumes an attempt, not the entire observation job.
Never retry partial execution, execution errors or uncertain Action transport.
"""
import copy
import json
import time
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes

from luggage_sim_runtime.entry_survey import ObservationPlanInvalid


def execute_observation_goal(host, goal, name, *, timeout, clock=time.monotonic):
    attempts=goal.request.num_planning_attempts
    if attempts<1:raise ValueError('POSITIVE_OBSERVATION_PLANNING_ATTEMPTS_REQUIRED')
    deadline=clock()+timeout
    candidate=copy.deepcopy(goal)
    candidate.request.num_planning_attempts=1
    guard = getattr(host, 'uld_guard', None)
    if guard is not None:
        candidate.planning_options.plan_only = True
    for index in range(attempts):
        remaining=deadline-clock()
        if remaining<=0:raise TimeoutError('OBSERVE_PLANNING_DEADLINE')
        wrapped=host.action(host.move,candidate,name,remaining,deadline=deadline)
        result=wrapped.result
        code=result.error_code.val
        executed=result.executed_trajectory
        retry=(wrapped.status==GoalStatus.STATUS_ABORTED and code==MoveItErrorCodes.INVALID_MOTION_PLAN
            and not executed.joint_trajectory.points and not executed.multi_dof_joint_trajectory.points)
        host.record('observation_planning_attempt.json',json.dumps(dict(
            attempt=index+1,max_attempts=attempts,status=wrapped.status,error_code=code,
            joint_points_executed=len(executed.joint_trajectory.points),
            multi_dof_points_executed=len(executed.multi_dof_joint_trajectory.points),
            retryable_empty_invalid_plan=retry,remaining_s=max(0.,deadline-clock()))).encode())
        if clock()>=deadline:raise TimeoutError('OBSERVE_PLANNING_DEADLINE')
        if wrapped.status==GoalStatus.STATUS_SUCCEEDED and code==MoveItErrorCodes.SUCCESS:
            if guard is None:
                return wrapped
            if executed.joint_trajectory.points or executed.multi_dof_joint_trajectory.points:
                raise RuntimeError('UNEXPECTED_OBSERVATION_EXECUTION')
            planned = result.planned_trajectory
            if planned.multi_dof_joint_trajectory.points:
                raise ValueError('UNSUPPORTED_OBSERVATION_TRAJECTORY')
            if not guard.check(planned.joint_trajectory, name, host.record):
                if index + 1 < attempts:
                    continue
                raise ObservationPlanInvalid('ULD_PATH_COLLISION:'+name)
            from moveit_msgs.action import ExecuteTrajectory
            remaining = deadline - clock()
            if remaining <= 0:
                raise TimeoutError('OBSERVE_PLANNING_DEADLINE')
            terminal = host.action(host.view_execution, ExecuteTrajectory.Goal(trajectory=planned),
                                   name+'_dispatch', remaining, deadline=deadline)
            if (terminal.status != GoalStatus.STATUS_SUCCEEDED
                    or terminal.result.error_code.val != MoveItErrorCodes.SUCCESS):
                raise RuntimeError('OBSERVE_EXECUTION_FAILED:'+str(terminal.result.error_code.val))
            return terminal
        if not retry or index+1==attempts:
            failure='OBSERVE_MOVEIT:'+str(code)+':ACTION_STATUS:'+str(wrapped.status)
            # The retryable class provably never executed a point, so a caller
            # may rank another intent; every other terminal failure is motion
            # state a consumer must treat as hard.
            raise (ObservationPlanInvalid if retry else RuntimeError)(failure)
