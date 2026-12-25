"""Submit one admitted operation leg without changing its timed joint path.

The caller supplies the motion lock shared by *all* of its motion entry points,
current-source authorization and native suffix validation. This transport owns
an accepted or unresolved goal until a real terminal result is consumed. It has
no planner, vacuum, scene or occupancy write capability. Use outside the node's
executor callbacks (or with independently spinning callback groups).
"""
from dataclasses import dataclass, field
import hashlib
import json
import math
import threading
import time

from luggage_description.frame_contracts import vector
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, admit_operation_plan
from luggage_planning.joint_operation.execution import ValidationReceipt
from luggage_planning.joint_operation.revalidation import OperationRevalidation
from luggage_planning.planning_contract.attachment_geometry import AttachmentGeometry


ENDPOINT_JOINT_TOLERANCE_RAD = 0.01


def view_response_digest(response):
    from rosidl_runtime_py.convert import message_to_ordereddict

    data = json.dumps(message_to_ordereddict(response), sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(data.encode()).hexdigest()


@dataclass(frozen=True)
class MeasuredJointSample:
    positions: tuple
    stamp_ns: int
    stamp_valid: bool
    velocities: tuple = ()


@dataclass(frozen=True)
class MotionOutcome:
    success: bool
    terminal: bool
    submitted: bool
    reason: str
    controller_status: int = 0
    moveit_error_code: int = 0


@dataclass
class _Submission:
    leg: object
    read_joints: object
    dispatch_stamp_ns: int
    handle: object = None
    result: object = None
    rejected: bool = False
    stop_reason: str = ''
    uncertainty: str = ''
    capture_error: str = ''
    cancel_sent: bool = False
    stop_confirmation: object = None
    stop_sent: bool = False
    stop_started: float = 0.
    stop_overdue_recorded: bool = False
    on_accept: object = None
    ticket: object = None
    send_timing: dict = field(default_factory=dict)
    changed: threading.Event = field(default_factory=threading.Event)


class StrictOperationMotionPort:
    """One submission at a time; timeout/cancel is not a terminal receipt.

    `validate_current(plan, index, deadline=..., cancelled=...)` must call the
    actual native revalidation port with a captured current scene/attachment.
    `source_current(plan, index)` checks the actual preparation/source owners.
    Both callbacks are mandatory, and must never acquire the shared motion lock
    recursively. Storage liveness alone is not current-source authorization.
    """

    def __init__(self, node, *, motion_lock, start_tolerance_rad,
                 end_tolerance_rad, max_joint_age_ns, recorder=None, synthetic_controller=False,
                 exploration_guard=None):
        from moveit_msgs.action import ExecuteTrajectory
        from rclpy.action import ActionClient
        for tolerance in (start_tolerance_rad, end_tolerance_rad):
            if type(tolerance) not in (int, float) or not math.isfinite(tolerance) or tolerance < 0:
                raise ValueError('explicit finite nonnegative joint tolerances required')
        if type(max_joint_age_ns) is not int or max_joint_age_ns <= 0:
            raise ValueError('explicit positive measured joint age required')
        if not isinstance(motion_lock, type(threading.Lock())):
            raise ValueError('owner shared non-reentrant motion lock required')
        self.node, self.motion_lock, self.recorder = node, motion_lock, recorder
        self.start_tolerance_rad, self.end_tolerance_rad = start_tolerance_rad, end_tolerance_rad
        self.max_joint_age_ns = max_joint_age_ns
        self.exploration_guard = exploration_guard
        self.action = ExecuteTrajectory
        self.client = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self._lock, self._active = threading.RLock(), None
        self.hardware = self.watchdog = None
        if type(synthetic_controller) is not bool:
            raise ValueError('synthetic_controller must be an explicit boolean')
        if not synthetic_controller and not node.get_parameter('use_sim_time').value:
            from .hardware_dispatch import HardwareDispatch
            from .payload_watchdog import PayloadWatchdog
            from luggage_msgs.msg import VacuumIoV2
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            self.hardware = HardwareDispatch(node, self._record)
            self.watchdog = PayloadWatchdog(self.cancel)
            group = MutuallyExclusiveCallbackGroup()
            self._vacuum_subscription = node.create_subscription(
                VacuumIoV2, '/vacuum/io_v2', self.watchdog.update, 10, callback_group=group)
            self._watchdog_timer = node.create_timer(.01, self.watchdog.check, callback_group=group)
        from std_msgs.msg import String
        from action_msgs.msg import GoalStatusArray
        from rclpy.qos import qos_profile_action_status_default
        self._stop_message = String
        self._stop_publisher = node.create_publisher(String, '/trajectory_execution_event', 10)
        self._controller_active, self._controller_status_stamp_ns = True, -1
        self._status_subscription = node.create_subscription(GoalStatusArray,
            '/elfin_arm_controller/follow_joint_trajectory/_action/status',
            self._controller_status, qos_profile_action_status_default)

    def _begin_leg(self, leg, deadline):
        if self.hardware:
            self.watchdog.enter_leg(leg.name, leg.phase == 'carry')
            session = self.hardware.freeze(deadline)
            if leg.phase == 'carry' and session != self.watchdog.source_instance:
                raise ValueError('VACUUM_SESSION_MISMATCH')

    def _ticket(self, goal, leg, request_id, digest, index, limits, deadline):
        if self.hardware:
            if self.watchdog.check():
                raise ValueError('CARRY_FAULT')
            return self.hardware.prepare(goal.trajectory.joint_trajectory,
                request_id, digest, index, leg.name, limits, deadline)

    def _controller_status(self, message):
        with self._lock:
            self._controller_active = any(item.status in (1, 2, 3) for item in message.status_list)
            self._controller_status_stamp_ns = self.node.get_clock().now().nanoseconds

    def confirm_stationary(self, read_joints, deadline, cancelled):
        """Acquire a new standstill interval after a verified hardware terminal."""
        from .stop_confirmation import StopConfirmation
        check = StopConfirmation(self.node.get_clock().now().nanoseconds)
        while time.monotonic() < deadline and not cancelled():
            sample = read_joints()
            with self._lock:
                inactive = (self._active is None and not self._controller_active
                            and self._controller_status_stamp_ns >= self.hardware.last_grant.authorized_ns)
            if check.observe(sample, now_ns=self.node.get_clock().now().nanoseconds,
                             max_age_ns=self.max_joint_age_ns, controller_inactive=inactive):
                self._record('recovery_stationary.json', json.dumps(dict(
                    first_ns=check.first_still_ns, last_ns=sample.stamp_ns,
                    positions=sample.positions)).encode())
                return
            time.sleep(.01)
        raise ValueError('RECOVERY_STANDSTILL_UNCONFIRMED')

    def _record(self, kind, raw):
        if self.recorder is not None:
            self.recorder(kind, raw)

    def _joints(self, read_joints, expected, tolerance, *, not_before=None):
        sample = read_joints()
        if type(sample) is not MeasuredJointSample or sample.stamp_valid is not True:
            raise ValueError('MEASURED_JOINT_STAMP_REQUIRED')
        if type(sample.stamp_ns) is not int or sample.stamp_ns < 0:
            raise ValueError('INVALID_MEASURED_JOINT_STAMP')
        now = self.node.get_clock().now().nanoseconds
        if not 0 <= now - sample.stamp_ns <= self.max_joint_age_ns:
            raise ValueError('STALE_OR_FUTURE_MEASURED_JOINTS')
        if not_before is not None and sample.stamp_ns < not_before:
            raise ValueError('PRE_SUBMISSION_ENDPOINT_SAMPLE')
        q = vector(sample.positions, 6, 'measured_joint_positions')
        self._record('motion_measured_joints', json.dumps({
            'q': q, 'stamp_ns': sample.stamp_ns, 'clock_ns': now,
            'expected': expected, 'tolerance_rad': tolerance}).encode())
        # Raw joint coordinates: a full turn is not interchangeable here.
        if max(abs(a-b) for a,b in zip(q, expected)) > tolerance:
            raise ValueError('MEASURED_JOINTS_MISMATCH')
        return q

    @staticmethod
    def _admitted(validation, plan, index, geometry):
        if type(validation) is not OperationRevalidation:
            return False
        receipt = validation.receipt
        expected_geometry = geometry.digest() if plan.legs[index].phase == 'carry' else ''
        if (type(receipt) is not ValidationReceipt or receipt.accepted is not True
                or receipt.identity != plan.identity or receipt.plan_digest != plan.plan_digest
                or receipt.certificate_id != plan.certificate_id or receipt.next_leg_index != index
                or receipt.attachment_geometry_digest != expected_geometry):
            return False
        return all(isinstance(value, str) and len(value) == 64
                   and all(c in '0123456789abcdef' for c in value)
                   for value in (validation.native_validation_id, validation.current_scene_sha256))

    def execute(self, plan, index, *, expected_identity, expected_digest,
                geometry, validate_current, source_current, read_joints,
                deadline, cancelled, on_accept=None):
        """Validate then submit once. A nonterminal result still owns motion.

        After a nonterminal outcome, call poll_terminal() until it returns a
        terminal outcome. Do not send any other motion or release the payload.
        A transport exception is uncertain and requires owner reconciliation;
        there is deliberately no force-clear API.
        """
        with self._lock:
            if self._active is not None:
                return MotionOutcome(False, False, False, 'MOTION_SUBMISSION_UNRESOLVED')
        if not self.motion_lock.acquire(blocking=False):
            return MotionOutcome(False, True, False, 'SHARED_MOTION_BUSY')
        submitted = False
        try:
            admit_operation_plan(plan, expected_identity, expected_digest)
            if (type(index) is not int or not 0 <= index < 6
                    or tuple(leg.name for leg in plan.legs) !=
                       ('align','pick_contact','pick_lift','carry','place_release','place_retreat')
                    or tuple(leg.phase for leg in plan.legs) !=
                       ('pick','pick','carry','carry','carry','retreat')):
                raise ValueError('UNSUPPORTED_COMPLETE_CHAIN')
            if plan.legs[index].phase == 'carry' and type(geometry) is not AttachmentGeometry:
                raise ValueError('ACTUAL_GEOMETRY_REQUIRED')
            if type(deadline) not in (int,float) or not math.isfinite(deadline):
                raise ValueError('FINITE_DEADLINE_REQUIRED')
            if cancelled() or time.monotonic() >= deadline:
                raise ValueError('CANCELLED_OR_DEADLINE')
            self._begin_leg(plan.legs[index], deadline)
            if source_current(plan, index) is not True:
                raise ValueError('CURRENT_SOURCE_REFUSED')
            validation = validate_current(plan, index, deadline=deadline, cancelled=cancelled)
            if self.watchdog and self.watchdog.check():
                raise ValueError('CARRY_FAULT')
            if not self._admitted(validation, plan, index, geometry):
                raise ValueError('BOUND_NATIVE_ADMISSION_REQUIRED')
            leg = plan.legs[index]
            q = vector(validation.receipt.actual_joints, 6, 'native_actual_joints')
            if max(abs(a-b) for a,b in zip(q, leg.knots[0].positions)) > self.start_tolerance_rad:
                raise ValueError('NATIVE_START_JOINTS_MISMATCH')
            while not self.client.server_is_ready():
                if cancelled() or time.monotonic() >= deadline:
                    raise ValueError('CONTROLLER_NOT_READY')
                time.sleep(min(.01, max(0., deadline-time.monotonic())))
            from rclpy.serialization import serialize_message
            from trajectory_msgs.msg import JointTrajectoryPoint
            goal = self.action.Goal()
            goal.trajectory.joint_trajectory.joint_names = list(OPERATION_JOINTS)
            for knot in leg.knots:
                point = JointTrajectoryPoint()
                point.positions, point.velocities = list(knot.positions), list(knot.velocities)
                point.accelerations, point.effort = list(knot.accelerations), list(knot.effort)
                point.time_from_start.sec, point.time_from_start.nanosec = divmod(knot.time_from_start_ns, 10**9)
                goal.trajectory.joint_trajectory.points.append(point)
            self._record('motion_goal', serialize_message(goal))
            self._record('motion_admission', json.dumps({
                'plan_digest': plan.plan_digest, 'certificate_id': plan.certificate_id,
                'index': index, 'native_validation_id': validation.native_validation_id,
                'scene_sha256': validation.current_scene_sha256}).encode())
            if source_current(plan, index) is not True:
                raise ValueError('CURRENT_SOURCE_CHANGED')
            self._joints(read_joints, leg.knots[0].positions, self.start_tolerance_rad)
            if cancelled() or time.monotonic() >= deadline:
                raise ValueError('CANCELLED_OR_DEADLINE')
            ticket = self._ticket(goal, leg, plan.identity.request_id, plan.plan_digest,
                                  index, validation.timed_limits, deadline)
            if ticket and ticket.request.trajectory_digest != validation.trajectory_digest:
                raise ValueError('NATIVE_TRAJECTORY_DIGEST_MISMATCH')
            submitted = True
            return self._send_checked_goal(goal,leg,read_joints,deadline,cancelled,
                                           on_accept=on_accept, ticket=ticket)
        except Exception as exc:
            return MotionOutcome(False, not submitted, submitted, str(exc) or type(exc).__name__)
        finally:
            if not submitted:
                self.motion_lock.release()

    def execute_observation(self,leg,*,model_sha256,validate_current,source_current,
                            read_joints,deadline,cancelled,clearance=None,snapshot=None):
        """Additional post-release view, separately certified, under same owner.

        Never represent this as a replacement operation leg or six-leg receipt.
        Exact native request/response, original timed knots, empty attachment and
        current source are required before the shared controller transport.
        """
        if leg.name!='post_place_explore' or leg.phase!='retreat':
            return MotionOutcome(False,True,False,'UNLOADED_POST_RELEASE_VIEW_REQUIRED')
        def verify_clearance(request):
            if self.exploration_guard is None:
                return
            from moveit_msgs.msg import PlanningScene
            from rclpy.serialization import deserialize_message
            if (clearance is None or snapshot is None or snapshot.model_hash != model_sha256
                    or snapshot.scene_revision != request.scene_revision
                    or request.request_id != leg.trajectory_request_id
                    or request.scene_digest != hashlib.sha256(snapshot.scene_cdr).hexdigest()
                    or request.route_digest != hashlib.sha256(
                        json.dumps(leg.trajectory_record(), sort_keys=True).encode()).hexdigest()
                    or deserialize_message(snapshot.scene_cdr, PlanningScene) != request.load_state_scenes[0]
                    or self.exploration_guard.verify(clearance, request.legs[0].knots, snapshot) is not True):
                raise ValueError('EXPLORATION_CLEARANCE_REQUIRED')
            if type(clearance.expires) not in (int, float) or not math.isfinite(clearance.expires):
                raise ValueError('INVALID_OR_EXPIRED_ULD_CLEARANCE')
            return clearance.expires

        return self._execute_empty_view(leg,model_sha256=model_sha256,
            validate_current=validate_current,source_current=source_current,
            read_joints=read_joints,deadline=deadline,cancelled=cancelled,on_dispatch=lambda:None,
            verify_clearance=verify_clearance)

    def execute_pickup_view(self,leg,*,model_sha256,validate_current,source_current,
                            read_joints,deadline,cancelled,on_dispatch):
        """Separate pre-seal admission; use the same terminal-owned transport."""
        if leg.name!='align' or leg.phase!='pick' or not callable(on_dispatch):
            return MotionOutcome(False,True,False,'EMPTY_PRE_PICK_VIEW_REQUIRED')
        return self._execute_empty_view(leg,model_sha256=model_sha256,
            validate_current=validate_current,source_current=source_current,
            read_joints=read_joints,deadline=deadline,cancelled=cancelled,on_dispatch=on_dispatch)

    def _execute_empty_view(self,leg,*,model_sha256,validate_current,source_current,
                            read_joints,deadline,cancelled,on_dispatch,verify_clearance=None):
        from rclpy.serialization import serialize_message
        from luggage_description.frame_sequence_contracts import validate_joint_trajectory
        from luggage_planning.joint_operation.certification import _wire_leg,_valid_response
        with self._lock:
            if self._active is not None:
                return MotionOutcome(False,False,False,'MOTION_SUBMISSION_UNRESOLVED')
        if not self.motion_lock.acquire(blocking=False):
            return MotionOutcome(False,True,False,'SHARED_MOTION_BUSY')
        submitted=False
        try:
            if leg.joint_names!=OPERATION_JOINTS:
                raise ValueError('CANONICAL_EMPTY_VIEW_JOINTS_REQUIRED')
            validate_joint_trajectory(leg.trajectory_record(),leg.trajectory_scene_revision)
            if not math.isfinite(deadline) or cancelled() or time.monotonic()>=deadline:
                raise ValueError('CANCELLED_OR_DEADLINE')
            if source_current() is not True:raise ValueError('CURRENT_SOURCE_REFUSED')
            self._begin_leg(leg, deadline)
            request,response=validate_current(leg)
            wire=_wire_leg(leg);wire.load_state_index=0;wire.carrying=False
            if (len(request.legs)!=1 or request.legs[0]!=wire
                    or len(request.load_state_scenes)!=1
                    or request.load_state_scenes[0].robot_state.attached_collision_objects
                    or request.scene_revision!=leg.trajectory_scene_revision):
                raise ValueError('EXACT_UNLOADED_VIEW_CERTIFICATION_REQUIRED')
            reason=_valid_response(response,request,model_sha256)
            if reason:raise ValueError(reason)
            goal=self.action.Goal();goal.trajectory.joint_trajectory=wire.knots
            self._record('observation_motion_goal',serialize_message(goal))
            admission = dict(route_digest=request.route_digest, scene_digest=request.scene_digest)
            if verify_clearance is not None and self.exploration_guard is not None:
                admission.update(robot_state_stamp_ns=leg.robot_state_stamp_ns,
                                 native_validation_id=view_response_digest(response))
            else:
                admission['native_validation_id'] = hashlib.sha256(serialize_message(response)).hexdigest()
            self._record('observation_motion_admission.json', json.dumps(admission).encode())
            if source_current() is not True:raise ValueError('CURRENT_SOURCE_CHANGED')
            self._joints(read_joints,leg.knots[0].positions,self.start_tolerance_rad)
            if cancelled() or time.monotonic()>=deadline:raise ValueError('CANCELLED_OR_DEADLINE')
            if not self.client.server_is_ready():raise ValueError('CONTROLLER_NOT_READY')
            ticket = self._ticket(goal, leg, request.request_id, request.route_digest, 0,
                (request.joint_velocity_limits, request.joint_acceleration_limits), deadline)
            expires = None
            if verify_clearance is not None:
                expires = verify_clearance(request)
                if cancelled() or time.monotonic() >= deadline:
                    raise ValueError('CANCELLED_OR_DEADLINE')
            on_dispatch()
            submitted=True
            return self._send_checked_goal(goal,leg,read_joints,deadline,cancelled,ticket=ticket,
                                           clearance_expires=expires)
        except Exception as error:
            return MotionOutcome(False,not submitted,submitted,str(error) or type(error).__name__)
        finally:
            if not submitted:self.motion_lock.release()

    def _record_dispatch(self, goal, deadline):
        trajectory = goal.trajectory.joint_trajectory
        end = trajectory.points[-1].time_from_start
        self._record('motion_dispatch.json', json.dumps(dict(
            monotonic_ns=time.monotonic_ns(), deadline_monotonic_s=deadline,
            joint_names=list(trajectory.joint_names),
            planned_duration_ns=end.sec*10**9 + end.nanosec)).encode())

    def _send_checked_goal(self,goal,leg,read_joints,deadline,cancelled,on_accept=None,*,ticket,
                           clearance_expires=None):
        """Transport shared by certified operation and post-release view paths.

        Caller owns the motion lock and has checked the exact timed goal. This
        method retains that lock until an actual terminal receipt is consumed.
        """
        session = _Submission(leg, read_joints, self.node.get_clock().now().nanoseconds,
                              on_accept=on_accept, ticket=ticket)
        with self._lock:
            self._active = session
        if self.hardware:
            from .hardware_dispatch import GrantRefused
            try:
                if ticket is None or cancelled() or self.watchdog.check():
                    raise GrantRefused('HARDWARE_DISPATCH_REFUSED')
                self.hardware.authorize(ticket, deadline)
            except Exception as exc:
                with self._lock:
                    if isinstance(exc, GrantRefused) and not session.stop_reason:
                        self._active = None
                        self.motion_lock.release()
                        return MotionOutcome(False, True, False, str(exc))
                    # A delayed reply or capture failure can leave a live grant.
                    session.rejected = True
                    self._stop(session, 'AUTHORIZATION_UNCERTAIN')
                    return MotionOutcome(False, False, False, str(exc))
        guarded = clearance_expires is not None and not self.hardware
        if guarded:
            try:
                self._record_dispatch(goal, deadline)
                refusal = 'CANCELLED' if cancelled() else ''
            except Exception as exc:
                refusal = str(exc) or type(exc).__name__
        with self._lock:
            if guarded:
                refusal = session.stop_reason or refusal
                begin = time.monotonic_ns()
                if begin / 10**9 >= clearance_expires:
                    refusal = refusal or 'INVALID_OR_EXPIRED_ULD_CLEARANCE'
                if begin / 10**9 >= deadline:
                    refusal = refusal or 'DEADLINE'
                if refusal:
                    self._active = None
                    self.motion_lock.release()
                    return MotionOutcome(False, True, False, refusal)
            # Even a synchronous send failure can mean transmission happened.
            try:
                if not guarded:
                    self._record_dispatch(goal, deadline)
                if self.hardware and (session.stop_reason or self.watchdog.check() or cancelled() or
                                      time.monotonic_ns() >= ticket.request.expires_monotonic_ns):
                    session.rejected = True
                    self._stop(session, 'CANCELLED_BEFORE_SEND')
                    return MotionOutcome(False, False, False, session.stop_reason)
                future = self.client.send_goal_async(goal)
                if guarded:
                    returned = time.monotonic_ns()
                    session.send_timing = dict(send_begin_monotonic_ns=begin, send_return_monotonic_ns=returned)
                future.add_done_callback(lambda accepted: self._accepted(session, accepted))
                if guarded and returned / 10**9 >= clearance_expires:
                    self._stop(session, 'INVALID_OR_EXPIRED_ULD_CLEARANCE')
            except Exception as exc:
                session.uncertainty = 'GOAL_TRANSPORT_UNCERTAIN:' + type(exc).__name__
        while True:
            try:
                if self.watchdog and self.watchdog.check():
                    stop = 'CARRY_FAULT'
                else:
                    stop = 'CANCELLED' if cancelled() else ('DEADLINE' if time.monotonic() >= deadline else '')
            except Exception:
                stop = 'CANCELLATION_CHECK_FAILED'
            with self._lock:
                if stop:
                    self._stop(session, stop)
                elif session.uncertainty:
                    self._stop(session, 'TRANSPORT_UNCERTAIN')
            outcome = self.poll_terminal()
            if outcome is not None:
                return outcome
            with self._lock:
                if stop or session.uncertainty or ((self.hardware or guarded) and session.stop_reason):
                    return MotionOutcome(False, False, True,
                        session.uncertainty or session.stop_reason)
            session.changed.wait(min(.01, max(0., deadline-time.monotonic())))
            session.changed.clear()

    def _stop(self, session, reason):
        # Called under _lock, including by a late-acceptance callback.
        session.stop_reason = session.stop_reason or reason
        if session.stop_confirmation is None:
            from .stop_confirmation import StopConfirmation
            session.stop_confirmation = StopConfirmation(self.node.get_clock().now().nanoseconds)
            session.stop_started = time.monotonic()
        if session.ticket is not None:
            try:
                self.hardware.stop(session.ticket)
            except Exception as exc:
                session.uncertainty = 'EXECUTOR_STOP_UNCERTAIN:' + type(exc).__name__
        # MoveIt 2.5.9 accepts ExecuteTrajectory cancel without stopping TEM.
        # Send its supported stop event only for our accepted, still-owned goal.
        if session.handle is not None and session.handle.accepted and not session.stop_sent:
            try:
                self._stop_publisher.publish(self._stop_message(data='stop'))
                session.stop_sent = True
                self._record('motion_stop_requested', json.dumps(dict(
                    reason=session.stop_reason, goal_uuid=list(bytes(session.handle.goal_id.uuid)),
                    stamp_ns=session.stop_confirmation.requested_stamp_ns)).encode())
            except Exception as exc:
                session.uncertainty = 'STOP_TRANSPORT_UNCERTAIN:' + type(exc).__name__
        if session.handle is not None and session.handle.accepted and not session.cancel_sent and session.result is None:
            session.cancel_sent = True
            try:
                session.handle.cancel_goal_async().add_done_callback(
                    lambda future: self._cancel_ack(session, future))
            except Exception as exc:
                session.uncertainty = 'CANCEL_TRANSPORT_UNCERTAIN:' + type(exc).__name__
        session.changed.set()

    def cancel(self):
        """Request stop; an acknowledgement never releases motion ownership."""
        with self._lock:
            if self._active is not None:
                self._stop(self._active, 'CANCELLED')

    def _accepted(self, session, future):
        with self._lock:
            try:
                handle = future.result()
                session.handle, session.rejected = handle, not handle.accepted
                try:
                    self._record('motion_acceptance', json.dumps({
                        'accepted': handle.accepted, 'goal_uuid': list(bytes(handle.goal_id.uuid)),
                        **session.send_timing}).encode())
                except Exception as exc:
                    session.capture_error = 'ACCEPTANCE:' + type(exc).__name__ + ':' + str(exc)
                    self._stop(session, 'ACCEPTANCE_CAPTURE_FAILED')
                if handle.accepted:
                    handle.get_result_async().add_done_callback(
                        lambda result: self._result(session, result))
                    if self.watchdog and self.watchdog.check():
                        self._stop(session, 'CARRY_FAULT')
                    elif session.stop_reason:
                        self._stop(session, session.stop_reason)
                    elif session.on_accept is not None:
                        session.on_accept()
            except Exception as exc:
                session.uncertainty = 'ACCEPTANCE_TRANSPORT_UNCERTAIN:' + type(exc).__name__
            session.changed.set()

    def _cancel_ack(self, session, future):
        with self._lock:
            try:
                from rclpy.serialization import serialize_message
                self._record('motion_cancel_ack', serialize_message(future.result()))
            except Exception as exc:
                session.uncertainty = 'CANCEL_ACK_UNCERTAIN:' + type(exc).__name__
            session.changed.set()

    def _result(self, session, future):
        with self._lock:
            try:
                from rclpy.serialization import serialize_message
                result = future.result()
                # Only terminal action statuses end controller ownership.
                if result.status not in (4,5,6):
                    raise ValueError('NONTERMINAL_CONTROLLER_RESULT')
                session.result = result
                try:
                    self._record('motion_terminal', serialize_message(result))
                except Exception as exc:
                    session.capture_error = 'TERMINAL:' + type(exc).__name__ + ':' + str(exc)
            except Exception as exc:
                session.uncertainty = 'RESULT_TRANSPORT_UNCERTAIN:' + type(exc).__name__
            session.changed.set()

    def poll_terminal(self):
        """Consume a real terminal outcome, then release the shared motion lock.

        None means unresolved. A second execution must not be attempted until
        the caller has consumed a terminal outcome for its previous submission.
        The owner must serialize execute() and poll_terminal(); executor callbacks
        only deliver receipts and never consume the owner's terminal outcome.
        """
        with self._lock:
            session = self._active
            if session is None:
                return None
            if (session.stop_reason and time.monotonic()-session.stop_started >= 5.
                    and not session.stop_overdue_recorded):
                self._record('motion_stop_unresolved', b'STOP_NOT_CONFIRMED_OWNERSHIP_RETAINED')
                session.stop_overdue_recorded = True
            if not session.rejected and session.result is None:
                return None
            if session.ticket is not None:
                if self.watchdog.check():
                    self._stop(session, 'CARRY_FAULT')
                if not session.stop_reason:
                    try:
                        if (session.rejected or session.result.status != 4
                                or session.result.result.error_code.val != 1):
                            self._stop(session, 'CONTROLLER_FAILED')
                        else:
                            succeeded = self.hardware.succeeded(session.ticket)
                            if succeeded is None:
                                return None
                            if not succeeded:
                                self._stop(session, 'EXECUTOR_SUCCESS_UNCONFIRMED')
                    except Exception:
                        self._stop(session, 'EXECUTOR_STATUS_UNCERTAIN')
                if session.stop_reason:
                    try:
                        if not self.hardware.stopped(session.ticket, session.dispatch_stamp_ns,
                                self.node.get_clock().now().nanoseconds):
                            return None
                    except Exception:
                        return None
            if session.stop_reason and not session.rejected:
                try:
                    confirmed = session.stop_confirmation.observe(session.read_joints(),
                        now_ns=self.node.get_clock().now().nanoseconds,
                        max_age_ns=self.max_joint_age_ns,
                        controller_inactive=(not self._controller_active and
                            self._controller_status_stamp_ns >= (session.dispatch_stamp_ns if session.ticket
                                else session.stop_confirmation.requested_stamp_ns)))
                except Exception:
                    confirmed = False
                if not confirmed:
                    if time.monotonic()-session.stop_started >= 5. and not session.stop_overdue_recorded:
                        self._record('motion_stop_unresolved', b'STOP_NOT_CONFIRMED_OWNERSHIP_RETAINED')
                        session.stop_overdue_recorded = True
                    return None
                self._record('motion_stop_confirmed', json.dumps(dict(
                    requested_stamp_ns=session.stop_confirmation.requested_stamp_ns,
                    confirmed_stamp_ns=self.node.get_clock().now().nanoseconds)).encode())
            status, code, success = 0, 0, False
            reason = 'CONTROLLER_REJECTED'
            if session.result is not None:
                status, code = session.result.status, session.result.result.error_code.val
                reason = session.stop_reason or ('CONTROLLER_SUCCEEDED' if status == 4 and code == 1
                                                else 'CONTROLLER_FAILED')
            checking_endpoint = status == 4 and code == 1 and not session.stop_reason
        # Preserve motion_lock, but let the executor deliver status, IO and
        # cancellation while the owner reads the measured endpoint.
        if checking_endpoint:
            try:
                self._joints(session.read_joints, session.leg.knots[-1].positions,
                             self.end_tolerance_rad, not_before=session.dispatch_stamp_ns)
                success = True
            except Exception as exc:
                reason = 'ENDPOINT_CHECK_FAILED:' + (str(exc) or type(exc).__name__)
        with self._lock:
            if self._active is not session:
                return None
            if checking_endpoint:
                if session.ticket:
                    if self.watchdog.check():
                        self._stop(session, 'CARRY_FAULT')
                    elif not success or session.capture_error:
                        # MoveIt success cannot discharge a failed physical endpoint.
                        self._stop(session, reason if not success else 'TERMINAL_CAPTURE_FAILED')
                if session.stop_reason:
                    return None
            if session.capture_error:
                success, reason = False, 'CONTROLLER_CAPTURE_FAILED:' + session.capture_error
            self._active = None
            self.motion_lock.release()
            return MotionOutcome(success, True, True, reason, status, code)
