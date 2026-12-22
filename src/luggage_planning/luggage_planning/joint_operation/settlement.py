"""Prediction bounds in metres, measured down from the admitted container pose."""
from dataclasses import dataclass
import math

from luggage_packing.continuous_support import SupportThresholds

DEFAULT_SETTLEMENT_LIMIT_M = SupportThresholds().max_predicted_settlement_m


def checked_interval(interval, max_predicted_settlement_m):
    if interval is None:
        interval = (0., 0.)
    if (not isinstance(interval, (list, tuple)) or len(interval) != 2
            or not all(type(v) in (int, float) and math.isfinite(v)
                       for v in (*interval, max_predicted_settlement_m))
            or max_predicted_settlement_m < 0
            or not 0 <= interval[0] <= interval[1] <= max_predicted_settlement_m + 1e-9):
        raise ValueError('INVALID_PREDICTED_SETTLEMENT_INTERVAL')
    return tuple(interval)


@dataclass(frozen=True)
class SettledObservationWindow:
    interval_m: tuple
    midpoint_drop_m: float
    tolerance_m: float

    def center(self, expected_z_container):
        return expected_z_container - self.midpoint_drop_m

    def matches(self, measured_z_container, expected_z_container):
        return abs(measured_z_container - self.center(expected_z_container)) <= self.tolerance_m


def settled_observation_window(interval, resolution, max_predicted_settlement_m):
    lo, hi = checked_interval(interval, max_predicted_settlement_m)
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('INVALID_OBSERVATION_RESOLUTION')
    return SettledObservationWindow((lo, hi), .5 * (lo + hi), resolution + 1e-9)
