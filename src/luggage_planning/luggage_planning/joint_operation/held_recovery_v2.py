"""Explicit recovery of one failed hardware operation under its retained owner."""
from dataclasses import asdict
import json
import math
import time

from luggage_planning.attachment.vacuum_backend import EMPTY
from .recovery_clearance import ClearanceGuard, UNAVAILABLE
from .recovery_ports import IndependentRecoveryPorts
from .safe_skip import RecoveryReceipt, SkipSafety
from .search_keys import input_key
from .skip_execution import clear_pickup_scene


def original_owner_token(session, plan, arrival_id):
    return f'{session.sequence}:{arrival_id}:{plan.plan_digest}'


class RecoveryAttempt:
    """One authorization, including pre-dispatch waits and feeder removal."""

    def __init__(self, parent, handle, clearance_port):
        self.parent, self.node, self.base = parent, parent.node, parent.ports
        self.handle, self.goal = handle, handle.request
        self.began = time.monotonic()
        self.clearance_port = clearance_port
        self.guard = None
        self.monitor_clear = self.clearance_lost = self.returned = False
        self.owns_session = False

    def now_ns(self):
        return self.node.get_clock().now().nanoseconds

    def checkpoint(self, stage):
        p = self.parent
        state = 'EMPTY' if self.base.recovery_release else 'HELD_OR_UNCERTAIN'
        row = dict(kind='held_recovery_v2', stage=stage, request_id=self.goal.request_id,
                   arrival_id=self.goal.arrival_id, plan_digest=self.goal.failed_plan_digest,
                   original_failure=self.failure, deadline_monotonic_s=self.deadline,
                   may_have_payload=p.machine.may_have_payload, motion_owned=p.owner.motion_lock.locked())
        p.journal.write(row)
        p.record('recovery_stage.json', json.dumps(row).encode())
        from luggage_msgs.action import RecoverHeldPayloadV2
        self.handle.publish_feedback(RecoverHeldPayloadV2.Feedback(
            stage=stage, payload_state=state, detail=self.goal.reason))

    def cancelled(self):
        if (self.handle.is_cancel_requested or self.parent.interlocked()
                or time.monotonic() >= self.deadline or self.now_ns() >= self.hold.expires_ns):
            return True
        # This predicate also runs during the hardware grant RPC / action
        # handoff and during motion. A broken interlock can never recover.
        if not self.returned:
            if not self.guard.interlocked():
                self.clearance_lost = True
            if self.monitor_clear:
                try:
                    self.guard.require_clear()
                except ValueError:
                    self.clearance_lost = True
        return self.clearance_lost

    def require_live(self):
        if self.cancelled():
            raise ValueError(UNAVAILABLE if self.clearance_lost else 'RECOVERY_CANCELLED_OR_EXPIRED')

    def held_geometry(self, *, releasing=False):
        self.require_live()
        if not self.parent.machine.may_have_payload:
            raise ValueError('RECOVERY_PAYLOAD_NOT_HELD')
        reading = self.parent.watchdog.reading(self.goal.failed_request_id, releasing=releasing)
        return self.hold.require_current(self.base, reading, self.now_ns())

    def authorize_clearance(self, stage):
        self.require_live()
        sample = self.guard.require_clear()
        self.parent.record('recovery_clearance.json', json.dumps(dict(
            stage=stage, authorization_id=self.guard.authorization, **asdict(sample))).encode())
        self.monitor_clear = stage == 'return_lower'
        self.require_live()
        # Evidence writes and the hardware grant can consume the sample age.
        self.guard.require_clear()

    def before_release(self):
        # The request recorder can block. Fence the actual service send while
        # the watchdog is already in its authorized RELEASING transaction.
        self.base.require_recovery_calibration()
        self.held_geometry(releasing=True)
        self.guard.require_clear()

    def empty_stamp(self):
        reading = self.parent.watchdog.reading('')
        if (reading.source_instance == self.hold.controller_session and reading.epoch == self.hold.seal.epoch
                and reading.confirmed(EMPTY, self.hold.seal.stamp_ns)):
            return reading.stamp_ns
        return 0

    def fresh_vacuum(self):
        return (False, False) if self.empty_stamp() else None

    def wait_vacuum(self, expected, *, after):
        if expected != (False, False):
            raise ValueError('RECOVERY_EXPECTED_EMPTY')
        after_ns = self.now_ns()
        while not self.cancelled():
            stamp = self.empty_stamp()
            if time.monotonic() >= after and stamp > after_ns:
                return stamp
            time.sleep(.01)
        raise ValueError('RECOVERY_EMPTY_UNCONFIRMED')

    def admit(self):
        p, base, goal = self.parent, self.base, self.goal
        self.plan, self.failure = p.machine.plan, p.journal.value['active']
        if p._restored_unresolved:
            raise ValueError('RESTORED_OWNERSHIP_REQUIRES_RECONCILIATION')
        if (self.plan is None or self.plan != base.plan or p.session is None
                or not p.machine.may_have_payload or base.released or base.recovery_release
                or goal.failed_request_id != self.plan.identity.request_id
                or goal.failed_plan_digest != self.plan.plan_digest
                or goal.arrival_id != base.observation.domain.instance_id
                or goal.original_owner_token != original_owner_token(p.session, self.plan, goal.arrival_id)
                or not self.failure or self.failure.get('owner_token') != goal.original_owner_token
                or self.failure.get('arrival_id') != goal.arrival_id
                or self.failure.get('request_id') != goal.failed_request_id
                or self.failure.get('plan_digest') != goal.failed_plan_digest
                or not self.failure.get('may_have_payload')):
            raise ValueError('RECOVERY_ORIGINAL_FAILURE_OWNERSHIP_MISMATCH')
        self.guard = ClearanceGuard(self.clearance_port, goal, base.static_world, self.now_ns)
        self.hold = base.physical_hold
        if self.hold is None or p.watchdog is None or base.hardware is None:
            raise ValueError('RECOVERY_MEASURED_ATTACHMENT_UNAVAILABLE')
        self.deadline = self.hold.window(self.began, goal.recovery_budget_s, self.now_ns())
        if (p.owner.motion_lock.locked() or p.pending_motion_command is not None
                or base.rpc.unresolved() or base.readonly_unresolved() or p.skip_box.owns_session):
            raise ValueError('RECOVERY_CONTROLLER_OR_RPC_UNRESOLVED')
        base.require_recovery_calibration()
        self.held_geometry()
        if not p.owner.continue_recovery(p.session, failed_request_key=p.handle,
                                         recovery_request_key=self.handle):
            raise ValueError('RECOVERY_OWNER_CONTINUATION_REFUSED')
        self.owns_session = True
        p.handle = self.handle
        p.directory = p.evidence_root / f'{time.monotonic_ns()}_recovery_{self.plan.plan_digest[:16]}'
        p.directory.mkdir(exist_ok=False)
        p.records, p.bytes = [], 0
        p.record('recover_held_payload_v2_goal', goal)
        p.record('original_hold.json', json.dumps(asdict(self.hold)).encode())
        base.deadline = self.deadline
        base.cancelled = base.rpc.cancelled = self.cancelled
        base.map_port.max_age_ms = base.map_age_limit_ms
        self.checkpoint('RECOVERY_VERIFY_STOP')
        self.require_live()
        receipt = base.hardware.recovery_stop(self.plan, self.hold.controller_session,
                                              self.deadline, self.cancelled)
        if receipt is None or receipt.stop_confirmed is not True:
            raise ValueError('RECOVERY_CONTROLLER_STOP_UNCONFIRMED')
        p.record('recovery_executor_stop', receipt)
        p.motion.confirm_stationary(base.joints, self.deadline, self.cancelled)
        self.held_geometry()
        return SkipSafety(True, False, True, goal.original_owner_token, input_key('verified-stop', receipt))

    def run(self, result):
        safety = self.admit()
        result.motion_terminal = True
        goal, p = self.goal, self.parent
        returned = IndependentRecoveryPorts(self).recover(goal, safety)
        if (type(returned) is not RecoveryReceipt or returned.success is not True
                or returned.failed_plan_digest != goal.failed_plan_digest
                or returned.owner_token != goal.original_owner_token or not returned.receipt_id
                or not all((returned.motion_terminal, returned.release_confirmed, returned.empty_confirmed))
                or p.owner.motion_lock.locked() or p.machine.may_have_payload
                or not self.base.recovery_release or self.fresh_vacuum() != (False, False)):
            raise ValueError('RECOVERY_RETURN_UNCONFIRMED')
        self.require_live()
        self.returned = result.empty_confirmed = True
        result.recovery_receipt_id = returned.receipt_id
        self.checkpoint('RETURNED_AWAITING_REMOVAL')
        feeder = p.skip_box.feeder
        result.disposition = 'RETURNED_AWAITING_REMOVAL'
        result.reason = 'FEEDER_REMOVE_UNAVAILABLE'
        if not feeder.service_is_ready():
            return
        self.require_live()
        self.checkpoint('FEEDER_REMOVE_PENDING')
        request = p.skip_box.feeder_type.Request(request_id=goal.request_id + ':remove',
            arrival_id=goal.arrival_id, expected_box_id=goal.arrival_id,
            owner_token=goal.original_owner_token, budget_s=min(30., max(0., self.deadline-time.monotonic())))
        try:
            response = self.base.rpc.call(feeder, request, self.deadline, 'feeder_remove')
        except RuntimeError as error:
            if str(error) == 'feeder_remove_BACKEND_UNAVAILABLE':
                return
            raise
        if (not response.success or not response.pickup_clear_confirmed or not response.receipt_id
                or response.arrival_id != goal.arrival_id or response.removed_box_id != request.expected_box_id):
            raise ValueError('RECOVERY_FEEDER_REMOVAL_UNCONFIRMED')
        result.removal_receipt_id = response.receipt_id
        self.require_live()
        if self.fresh_vacuum() != (False, False):
            raise ValueError('RECOVERY_EMPTY_UNCONFIRMED')
        clear_pickup_scene(self.base, self.deadline, verify_return=True)
        self.require_live()
        if self.fresh_vacuum() != (False, False):
            raise ValueError('RECOVERY_EMPTY_UNCONFIRMED')
        result.success = result.pickup_clear_confirmed = True
        result.retained_responsibility = False
        result.disposition, result.reason = 'SKIPPED', 'SAFE_SKIP_COMPLETE'


class HeldRecoveryV2Execution:
    def __init__(self, parent, clearance_port=None):
        from luggage_msgs.action import RecoverHeldPayloadV2
        from rclpy.action import ActionServer, GoalResponse, CancelResponse
        self.parent, self.action = parent, RecoverHeldPayloadV2
        self.clearance_port = clearance_port
        self.active = None

        def accept(goal):
            valid = (math.isfinite(goal.recovery_budget_s) and goal.recovery_budget_s > 0
                     and all(field.strip() for field in (goal.request_id, goal.arrival_id,
                         goal.pickup_task_id, goal.failed_request_id, goal.failed_plan_digest,
                         goal.original_owner_token, goal.reason)))
            return (GoalResponse.ACCEPT if valid and not parent._active.locked()
                    and not parent.pickup_view.owns_session else GoalResponse.REJECT)

        def cancel(handle):
            if parent.owner.request_stop(handle):
                parent.motion.cancel()
            return CancelResponse.ACCEPT

        self.server = ActionServer(parent.node, self.action, '/joint_operation/recover_held_payload_v2',
            goal_callback=accept, cancel_callback=cancel, execute_callback=self.execute,
            callback_group=parent.node._group)

    def _run(self, handle):
        p, goal = self.parent, handle.request
        binding = input_key('recover-held-payload-v2', goal)
        prior = p.journal.skip_receipt(goal.request_id)
        if prior is not None:
            if prior['binding'] != binding:
                raise ValueError('RECOVERY_REQUEST_ID_REBOUND')
            if prior['result']['success'] and (p.session is not None or p.journal.value['active']):
                raise ValueError('RECOVERY_COMPLETION_REQUIRES_RECONCILIATION')
            return self.action.Result(**prior['result'])
        if len(p.journal.value.get('skip_receipts', {})) >= p.journal.capacity:
            raise ValueError('SKIP_RECEIPT_CAPACITY')
        result = self.action.Result(disposition='HOLD_REQUIRED', retained_responsibility=True)
        attempt = RecoveryAttempt(p, handle, self.clearance_port)
        try:
            attempt.run(result)
        except Exception as error:
            reason = str(error) or type(error).__name__
            if (attempt.clearance_lost or UNAVAILABLE in reason or 'STATIC_PICKUP_PLATFORM' in reason
                    or 'RECOVERY_CURRENT_PICKUP_SUPPORT' in reason):
                reason = UNAVAILABLE
            result.reason = reason
            if attempt.owns_session:
                result.motion_terminal = result.motion_terminal and not p.owner.motion_lock.locked()
                if not p.machine.may_have_payload or not result.motion_terminal or p.interlocked():
                    result.disposition = 'FAULT'
        if attempt.owns_session:
            self.active = attempt
            p._uncertain = True
            if p.watchdog.fault:
                p.record('recovery_carry_fault.json', json.dumps(vars(p.watchdog.fault)).encode())
            attempt.checkpoint(result.disposition)
        result.receipt_id = input_key('held-recovery-terminal-v2', binding, result)
        if attempt.owns_session:
            p.record('recover_held_payload_v2_result', result)
        p.journal.remember_skip(goal.request_id, binding, {
            name: getattr(result, name) for name in result.get_fields_and_field_types()})
        if result.success:
            p.journal.finish(attempt.plan, attempt.now_ns())
            if not p.owner.finish(p.session):
                raise ValueError('RECOVERY_OWNER_DISCHARGE_REFUSED')
            p.session, p._uncertain, self.active = None, False, None
        return result

    def execute(self, handle):
        p = self.parent
        result = self.action.Result(disposition='FAULT', retained_responsibility=True)
        if not p._active.acquire(blocking=False):
            result.reason = 'OPERATION_BUSY'
        else:
            try:
                result = self._run(handle)
            except Exception as error:
                result.reason = str(error) or type(error).__name__
            finally:
                p._active.release()
        if result.success:
            handle.succeed()
        elif handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return result
