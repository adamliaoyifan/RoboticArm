"""Measured stop confirmation; cancellation acknowledgement is not standstill."""
from dataclasses import dataclass
import math


@dataclass
class StopConfirmation:
    requested_stamp_ns: int
    velocity_limit: float = .01
    hold_ns: int = 100_000_000
    first_still_ns: int | None = None
    previous: object = None

    def observe(self, sample, *, now_ns, max_age_ns, controller_inactive):
        stamp = sample.stamp_ns
        if (not controller_inactive or sample.stamp_valid is not True
                or type(stamp) is not int or stamp < self.requested_stamp_ns
                or not 0 <= now_ns-stamp <= max_age_ns
                or len(sample.positions) != 6
                or not all(math.isfinite(x) for x in sample.positions)):
            self.first_still_ns, self.previous = None, None
            return False
        old = self.previous
        if old is not None and stamp < old.stamp_ns:
            self.first_still_ns, self.previous = None, None
            return False
        if old is not None and stamp == old.stamp_ns:
            return False  # Re-reading one sample cannot establish a time interval.
        self.previous = sample
        velocities = getattr(sample, 'velocities', ())
        if old is not None and stamp-old.stamp_ns > max_age_ns:
            self.first_still_ns = None
        if len(velocities) != 6:
            if old is None or stamp-old.stamp_ns > max_age_ns:
                return False
            dt = (stamp-old.stamp_ns)/1e9
            velocities = tuple((a-b)/dt for a,b in zip(sample.positions, old.positions))
        if not all(math.isfinite(v) and abs(v) <= self.velocity_limit for v in velocities):
            self.first_still_ns = None
            return False
        if self.first_still_ns is None:
            self.first_still_ns = stamp
        return stamp-self.first_still_ns >= self.hold_ns


def verified_executor_stop(receipt, source_instance, goal_id, dispatch_stamp_ns, now_ns):
    """A controller fault can trigger GrpStop before MoveIt reports its abort."""
    if not receipt or not goal_id or not source_instance:
        return False
    stamp = receipt.stamp.sec * 10**9 + receipt.stamp.nanosec
    return (receipt.source_instance == source_instance and receipt.goal_id == goal_id
            and receipt.request_sequence > 0 and 0 <= receipt.stamp.nanosec < 10**9
            and dispatch_stamp_ns <= stamp <= now_ns and receipt.stop_return_code == 0
            and receipt.robot_state_valid and not receipt.moving and not receipt.estop
            and not receipt.safety_guard and receipt.standstill_confirmed
            and receipt.stop_confirmed and not receipt.fault_latched)
