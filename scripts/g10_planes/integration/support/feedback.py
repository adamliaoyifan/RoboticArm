"""Offline, single-request feedback loop for three already-certified D2 legs.

The controller tracks joint commands exactly at their knot times, then holds
position. Sensor reads use a virtual clock based on the input robot stamp.
Native certification, scene changes and observation stay with the caller.
"""

import json
import time

from luggage_description.frame_contracts import ContractError, finite_number, vector
from luggage_description.frame_sequence_contracts import validate_joint_trajectory
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, JointKnot, OperationLeg
from luggage_planning.motion.settle_criterion import SettleTracker


_PHASES = (("carry", "carry"), ("place_release", "carry"), ("place_retreat", "retreat"))
_FAULTS = (None, "missing_confirmation", "duplicate_confirmation", "late_confirmation",
           "no_arrival", "blocked_retreat")
_SECOND = 1_000_000_000
_BUDGET_S = 60
# D2 joint_operation/runtime.py polling interval and motion_planner_node defaults.
_POLL_NS = 10_000_000
_HOLD_S = 0.5
_VELOCITY_TOL = 0.02
_SETTLE_TIMEOUT_S = 8
_FEEDBACK_TOL_RAD = 0.01
_CHAIN_TOL_RAD = 1e-8  # joint_operation/contracts.py, including joint winding


def _error_rad(q, target):
    return max(abs(a - b) for a, b in zip(q, target, strict=True))


def _validate(legs, q_hold):
    """Check the complete input before the first command, including retreat."""
    if len(legs) != len(_PHASES) or any(type(leg) is not OperationLeg for leg in legs):
        raise ValueError("invalid_leg_sequence")
    first = legs[0]
    previous = q_hold
    for leg, expected in zip(legs, _PHASES):
        if (leg.name, leg.phase) != expected:
            raise ValueError("invalid_phase")
        if (leg.trajectory_request_id != first.trajectory_request_id
                or leg.robot_state_stamp_ns != first.robot_state_stamp_ns):
            raise ValueError("mixed_trajectory_identity")
        if leg.joint_names != OPERATION_JOINTS or any(type(k) is not JointKnot for k in leg.knots):
            raise ValueError("invalid_joints")
        validate_joint_trajectory(leg.trajectory_record(), first.trajectory_scene_revision)
        if len(leg.knots) < 2 or leg.knots[0].time_from_start_ns != 0:
            raise ValueError("invalid_leg_duration")
        if _error_rad(previous, leg.knots[0].positions) > _CHAIN_TOL_RAD:
            raise ValueError("discontinuous_start")
        previous = leg.knots[-1].positions


class _Controller:
    def __init__(self, fault):
        self.fault = fault
        self.events = []
        self.origin_ns = self.stamp_ns = 0
        self.release_ns = self.settled_ns = None
        self.release_count = self.retained_count = 0
        self.actual_q = self.observation = None
        self.joints = {}
        self.state = "holding"
        self.stage = "input"

    def record(self, event, **fields):
        self.events.append(dict(event=event, stamp_ns=self.stamp_ns, **fields))

    def check_deadline(self):
        if time.monotonic() >= self.deadline:
            raise TimeoutError("feedback_deadline")

    def advance(self, stamp_ns):
        self.check_deadline()
        if stamp_ns - self.origin_ns > _BUDGET_S * _SECOND:
            raise TimeoutError("virtual_deadline")
        self.stamp_ns = stamp_ns

    def read_joints(self):
        return tuple(self.joints[name] for name in OPERATION_JOINTS)

    def read_feedback(self, target):
        self.actual_q = vector(self.read_joints(), len(OPERATION_JOINTS), "joint_feedback")
        if _error_rad(self.actual_q, target) > _FEEDBACK_TOL_RAD:
            raise ValueError("feedback_tracking_error")

    def execute(self, index, leg, revalidate):
        self.stage = "revalidate_" + leg.name
        self.check_deadline()
        self.read_feedback(leg.knots[0].positions)
        valid = revalidate(index, leg, self.actual_q) is True
        if leg.name == "place_retreat" and self.fault == "blocked_retreat":
            valid = False
        self.record("revalidate", leg=leg.name, actual_q=self.actual_q, accepted=valid)
        self.check_deadline()
        if not valid:
            raise ValueError(self.stage + "_rejected")

        self.stage = "execute_" + leg.name
        start_ns = self.stamp_ns
        for i, knot in enumerate(leg.knots):
            self.advance(start_ns + knot.time_from_start_ns)
            self.joints.update(zip(leg.joint_names, knot.positions))
            if (self.fault == "no_arrival" and leg.name == "place_release"
                    and i == len(leg.knots) - 1):
                self.record("feedback_missing", leg=leg.name, index=i)
                raise ValueError("no_arrival")
            self.read_feedback(knot.positions)
            self.record("feedback", leg=leg.name, index=i, actual_q=self.actual_q)
        self.record("arrived", leg=leg.name, actual_q=self.actual_q)

    def settle(self, leg):
        self.stage = "settle_" + leg.name
        tracker = SettleTracker(_VELOCITY_TOL, _HOLD_S)
        start_ns = self.stamp_ns
        for elapsed in range(0, _SETTLE_TIMEOUT_S * _SECOND, _POLL_NS):
            self.advance(start_ns + elapsed)
            self.read_feedback(leg.knots[-1].positions)
            positions = dict(zip(OPERATION_JOINTS, self.actual_q))
            if tracker.update(elapsed / _SECOND, {}, positions):
                self.record("settled", leg=leg.name, actual_q=self.actual_q,
                            samples=elapsed // _POLL_NS + 1, hold_ns=elapsed,
                            peak_excursion_rad=tracker.peak_excursion)
                return
        self.record("unstable", leg=leg.name, actual_q=self.actual_q,
                    peak_excursion_rad=tracker.peak_excursion)
        raise TimeoutError("settle_timeout")

    def release(self, release_world):
        self.stage = "release"
        self.check_deadline()
        self.release_count += 1
        self.state = "release_unconfirmed"
        self.record("release_command", actual_q=self.actual_q)
        if self.fault == "missing_confirmation":
            raise ValueError("missing_confirmation")
        receipt_ns = self.stamp_ns
        if self.fault == "late_confirmation":
            receipt_ns = self.origin_ns + _BUDGET_S * _SECOND + 1
        for _ in range(2 if self.fault == "duplicate_confirmation" else 1):
            self.check_deadline()
            if receipt_ns - self.origin_ns > _BUDGET_S * _SECOND:
                self.advance(self.origin_ns + _BUDGET_S * _SECOND)
                self.record("late_confirmation_ignored", receipt_ns=receipt_ns)
                raise TimeoutError("late_confirmation")
            if self.release_ns is not None:
                self.record("duplicate_confirmation_ignored")
                continue
            self.release_ns = receipt_ns
            self.state = "released_pending_verification"
            self.record("release_confirmed")

        self.stage = "release_world"
        self.check_deadline()
        if release_world(self.actual_q) is not None:
            raise ValueError("release_world_rejected")
        self.retained_count += 1
        self.record("retained", actual_q=self.actual_q)
        self.check_deadline()

    def result(self, reason):
        self.record("terminal", stage=self.stage, state=self.state, reason=reason)
        return dict(accepted=self.state == "complete", state=self.state, reason=reason,
                    events=self.events, actual_q=self.actual_q, may_have_payload=self.release_ns is None,
                    release_count=self.release_count, confirmation_count=int(self.release_ns is not None),
                    retained_count=self.retained_count, release_ns=self.release_ns,
                    settled_ns=self.settled_ns, virtual_ns=self.stamp_ns - self.origin_ns,
                    observation=self.observation)


def replay(legs, q_hold, *, revalidate, release_world, observe, fault=None, deadline):
    """Run once under an absolute monotonic deadline. Callbacks are synchronous.

    revalidate(index, leg, actual_q) must return True. release_world(actual_q)
    must retain the payload in the private world and return None. After retreat
    observe(release_ns, settled_ns) finalizes that world and returns a JSON
    receipt with boolean accepted and overlap_rejected fields.
    """
    controller = _Controller(fault)
    try:
        controller.deadline = min(finite_number(deadline, "deadline"), time.monotonic() + _BUDGET_S)
        controller.check_deadline()
        if fault not in _FAULTS:
            raise ValueError("unknown_fault")
        controller.actual_q = vector(q_hold, len(OPERATION_JOINTS), "q_hold")
        _validate(legs, controller.actual_q)
        controller.joints.update(zip(OPERATION_JOINTS, controller.actual_q))
        controller.origin_ns = controller.stamp_ns = legs[0].robot_state_stamp_ns
        controller.execute(0, legs[0], revalidate)
        controller.execute(1, legs[1], revalidate)
        controller.settle(legs[1])
        controller.release(release_world)
        controller.execute(2, legs[2], revalidate)
        controller.settle(legs[2])
        controller.settled_ns = controller.stamp_ns
        controller.stage = "observe"
        controller.check_deadline()
        receipt = observe(controller.release_ns, controller.settled_ns)
        if not isinstance(receipt, dict):
            raise ValueError("missing_observation")
        json.dumps(receipt, allow_nan=False)
        controller.observation = receipt
        controller.check_deadline()
        if receipt.get("accepted") is not True:
            raise ValueError("observation_rejected")
        if receipt.get("overlap_rejected") is not True:
            raise ValueError("overlap_not_rejected")
        controller.state = "complete"
        return controller.result("complete")
    except ContractError as error:
        return controller.result(error.code)
    except Exception as error:
        return controller.result(str(error) or type(error).__name__)
