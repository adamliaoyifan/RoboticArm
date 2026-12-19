"""Exact held-return dispatch through the existing terminal-owned transport."""
import hashlib
import json
import math
import time

from luggage_planning.joint_operation.motion import MotionOutcome
from luggage_planning.joint_operation.recovery_planner import admit_return_plan
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS


def execute_return_leg(motion,plan,index,*,validate_current,source_current,read_joints,
                       deadline,cancelled,on_dispatch):
    from rclpy.serialization import serialize_message,deserialize_message
    from moveit_msgs.msg import PlanningScene
    from luggage_description.frame_sequence_contracts import validate_joint_trajectory
    from luggage_planning.joint_operation.certification import _wire_leg,_valid_response
    from luggage_planning.joint_operation.search_keys import exact_value
    with motion._lock:
        if motion._active is not None:return MotionOutcome(False,False,False,'MOTION_SUBMISSION_UNRESOLVED')
    if not motion.motion_lock.acquire(blocking=False):return MotionOutcome(False,True,False,'SHARED_MOTION_BUSY')
    submitted=False
    try:
        admit_return_plan(plan)
        if type(index) is not int or not 0<=index<3:raise ValueError('RECOVERY_LEG_INDEX_INVALID')
        if not math.isfinite(deadline) or deadline>plan.deadline:raise ValueError('RECOVERY_DEADLINE_RENEWAL_REFUSED')
        if cancelled() or time.monotonic()>=deadline:raise ValueError('CANCELLED_OR_DEADLINE')
        leg=plan.legs[index]
        validate_joint_trajectory(leg.trajectory_record(),leg.trajectory_scene_revision)
        if source_current() is not True:raise ValueError('RECOVERY_CURRENT_SOURCE_REFUSED')
        motion._begin_leg(leg, deadline)
        snapshot,request,response=validate_current(plan,index)
        wire=_wire_leg(leg);wire.load_state_index=0
        expected=deserialize_message(snapshot.scene_cdr,PlanningScene)
        if (request.request_id != plan.request_id or leg.trajectory_request_id != plan.request_id
                or leg.trajectory_scene_revision != plan.identity.scene_revision
                or len(request.legs)!=1 or request.legs[0]!=wire or len(request.load_state_scenes)!=1
                or exact_value(request.load_state_scenes[0])!=exact_value(expected)
                or snapshot.model_hash!=plan.identity.model_sha256
                or request.scene_digest!=hashlib.sha256(snapshot.scene_cdr).hexdigest()
                or request.route_digest!=plan.route_digest
                or request.scene_revision!=leg.trajectory_scene_revision):
            raise ValueError('EXACT_RECOVERY_NATIVE_CERTIFICATION_REQUIRED')
        reason=_valid_response(response,request,plan.identity.model_sha256)
        if reason:raise ValueError(reason)
        motion._joints(read_joints,leg.knots[0].positions,motion.start_tolerance_rad)
        if source_current() is not True:raise ValueError('RECOVERY_SOURCE_CHANGED')
        if cancelled() or time.monotonic()>=deadline:raise ValueError('CANCELLED_OR_DEADLINE')
        if not motion.client.server_is_ready():raise ValueError('CONTROLLER_NOT_READY')
        goal=motion.action.Goal();goal.trajectory.joint_trajectory=wire.knots
        motion._record('recovery_motion_goal',serialize_message(goal))
        motion._record('recovery_motion_admission.json',json.dumps(dict(index=index,
            route_digest=plan.route_digest,failed_plan_digest=plan.failed_plan_digest,
            native_validation_id=hashlib.sha256(serialize_message(response)).hexdigest())).encode())
        ticket = motion._ticket(goal, leg, request.request_id, plan.route_digest, index,
            (request.joint_velocity_limits, request.joint_acceleration_limits), deadline)
        on_dispatch(index)
        submitted=True
        return motion._send_checked_goal(goal,leg,read_joints,deadline,cancelled,ticket=ticket)
    except Exception as error:
        return MotionOutcome(False,not submitted,submitted,str(error) or type(error).__name__)
    finally:
        if not submitted:motion.motion_lock.release()
