"""Ordered skip protocol with explicit physical and ownership evidence.

The adapter owns transport/controller waits, recovery and feeder removal. This
coordinator cannot invent a motion plan, reset ownership or renew a deadline.
Every irreversible step has its receipt retained before another is attempted.
"""
from dataclasses import dataclass
import math
import time
import threading


@dataclass(frozen=True)
class SkipRequest:
    arrival_id: str
    pickup_task_id: str
    failed_request_id: str
    failed_plan_digest: str
    deadline: float
    reason: str
    may_have_payload: bool
    physical_placed: bool = False


@dataclass(frozen=True)
class SkipSafety:
    motion_terminal: bool
    empty_confirmed: bool
    attachment_certain: bool
    owner_token: str
    evidence_id: str


@dataclass(frozen=True)
class RecoveryReceipt:
    success: bool
    receipt_id: str
    failed_plan_digest: str
    owner_token: str
    motion_terminal: bool
    empty_confirmed: bool
    release_confirmed: bool
    reason: str


@dataclass(frozen=True)
class RemovalReceipt:
    success: bool
    receipt_id: str
    arrival_id: str
    pickup_clear_confirmed: bool
    reason: str


@dataclass(frozen=True)
class SkipOutcome:
    disposition: str
    reason: str
    safety: object = None
    recovery: object = None
    removal: object = None


class SafeSkip:
    def __init__(self,ports,*,clock=time.monotonic):
        self.ports,self.clock=ports,clock
        self.finished,self.requests={},{}
        self.lock=threading.RLock()

    def run(self,request):
        with self.lock:
            return self._run(request)

    def _run(self,request):
        if (type(request) is not SkipRequest or not all((request.arrival_id,request.pickup_task_id,
                request.failed_request_id,request.reason)) or not math.isfinite(request.deadline)
                or type(request.may_have_payload) is not bool or type(request.physical_placed) is not bool):
            raise ValueError('EXPLICIT_SKIP_REQUEST_REQUIRED')
        key=request.arrival_id
        if key in self.requests and self.requests[key]!=request:raise ValueError('SKIP_REQUEST_REBOUND')
        self.requests[key]=request
        if key in self.finished:return self.finished[key]
        safety=recovery=removal=None
        def finish(reason,success=False):
            outcome=SkipOutcome('SKIPPED' if success else 'FAULT',reason,safety,recovery,removal)
            # Cache the physical outcome before evidence I/O; a capture error
            # cannot make a repeated caller issue another removal.
            self.finished[key]=outcome
            try:
                self.ports.record(request,outcome)
            except Exception as error:
                outcome=SkipOutcome('FAULT','SKIP_CAPTURE_FAILED:'+str(error),safety,recovery,removal)
                self.finished[key]=outcome
            return outcome
        def live():return self.clock()<request.deadline
        try:
            if request.physical_placed:return finish('PLACED_WITH_INCOMPLETE_WITHDRAWAL_OR_CONFIRMATION')
            if not live():return finish('BOX_EXECUTION_BUDGET_EXHAUSTED')
            safety=self.ports.stop_and_confirm(request)
            if (type(safety) is not SkipSafety or safety.motion_terminal is not True
                    or not safety.evidence_id or not safety.owner_token):
                return finish('CONTROLLER_TERMINAL_NOT_CONFIRMED')
            if safety.attachment_certain is not True:return finish('ATTACHMENT_UNCERTAIN')
            if request.may_have_payload or not safety.empty_confirmed:
                if not request.failed_plan_digest:return finish('HELD_RETURN_FAILURE_BINDING_MISSING')
                if not live():return finish('BOX_EXECUTION_BUDGET_EXHAUSTED')
                recovery=self.ports.recover(request,safety)
                if (type(recovery) is not RecoveryReceipt or recovery.success is not True
                        or not recovery.receipt_id or recovery.failed_plan_digest!=request.failed_plan_digest
                        or recovery.owner_token!=safety.owner_token or not all((recovery.motion_terminal,
                            recovery.empty_confirmed,recovery.release_confirmed))):
                    return finish('SAFE_RETURN_NOT_CONFIRMED')
                safety=self.ports.stop_and_confirm(request)
            if (type(safety) is not SkipSafety or not all((safety.motion_terminal,safety.empty_confirmed,
                    safety.attachment_certain,safety.evidence_id,safety.owner_token))):
                return finish('TERMINAL_EMPTY_STATE_NOT_CONFIRMED')
            if not live():return finish('BOX_EXECUTION_BUDGET_EXHAUSTED')
            removal=self.ports.remove_and_confirm(request,safety)
            if (type(removal) is not RemovalReceipt or removal.success is not True
                    or removal.arrival_id!=request.arrival_id or not removal.receipt_id
                    or removal.pickup_clear_confirmed is not True):
                return finish('PICKUP_REMOVAL_NOT_CONFIRMED')
            if not live():return finish('BOX_EXECUTION_BUDGET_EXHAUSTED')
            return finish('SAFE_SKIP_COMPLETE',True)
        except Exception as error:
            return finish('SKIP_BLOCKED:'+type(error).__name__+':'+str(error))
