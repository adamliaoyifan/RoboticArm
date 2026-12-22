"""ROS-free quality checks for OperationLeg and JointTrajectory inputs."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TrajectoryQualityLimits:
    max_duration_s: float
    max_joint_step_rad: float
    max_joint_excursion_rad: float
    max_joint_travel_rad: float
    reason_prefix: str


EXPLORE_QUALITY_LIMITS = TrajectoryQualityLimits(60., 5.5, 6., 7.5, 'EXPLORATION_')
OBSERVATION_RETURN_QUALITY_LIMITS = TrajectoryQualityLimits(90., 5.5, 9., 16., '')


@dataclass(frozen=True)
class TrajectoryQualityMetrics:
    duration_s: float
    max_step_rad: float
    max_excursion_rad: float
    max_travel_rad: float


@dataclass(frozen=True)
class TrajectoryQuality:
    accepted: bool
    reason: str | None
    metrics: TrajectoryQualityMetrics | None


def _time_ns(point):
    if hasattr(point, 'time_from_start_ns'):
        return point.time_from_start_ns
    duration = point.time_from_start
    if (type(duration.sec) is not int or type(duration.nanosec) is not int
            or not 0 <= duration.nanosec < 10**9):
        return None
    return duration.sec * 10**9 + duration.nanosec


def validate_and_measure_trajectory_quality(trajectory, *, canonical_joints, limits):
    """Measure each joint without wrapping. Invalid knots have no usable metrics."""
    invalid = TrajectoryQuality(False, limits.reason_prefix + 'INVALID_TRAJECTORY', None)
    try:
        points = trajectory.knots if hasattr(trajectory, 'knots') else trajectory.points
        if (tuple(trajectory.joint_names) != tuple(canonical_joints)
                or not canonical_joints or len(points) < 2):
            return invalid
        times = [_time_ns(p) for p in points]
        if (times[0] != 0 or any(type(t) is not int or not 0 <= t < 2**31 * 10**9 for t in times)
                or any(a >= b for a, b in zip(times, times[1:]))):
            return invalid
        knots = np.asarray([(p.positions, p.velocities, p.accelerations) for p in points])
        if (knots.shape != (len(points), 3, len(canonical_joints))
                or knots.dtype.kind not in 'fiu' or not np.isfinite(knots).all()):
            return invalid
    except (AttributeError, TypeError, ValueError, OverflowError):
        return invalid

    with np.errstate(over='raise', invalid='raise'):
        try:
            positions = knots[:, 0].astype(float, copy=False)
            steps = np.abs(np.diff(positions, axis=0))
            metrics = TrajectoryQualityMetrics(
                duration_s=times[-1] / 10**9,
                max_step_rad=float(steps.max()),
                max_excursion_rad=float(np.ptp(positions, axis=0).max()),
                max_travel_rad=float(steps.sum(axis=0).max()))
        except FloatingPointError:
            return invalid

    for value, maximum, reason in (
            (metrics.max_step_rad, limits.max_joint_step_rad, 'EXCESSIVE_JOINT_STEP'),
            (metrics.max_excursion_rad, limits.max_joint_excursion_rad, 'EXCESSIVE_JOINT_EXCURSION'),
            (metrics.max_travel_rad, limits.max_joint_travel_rad, 'EXCESSIVE_JOINT_TRAVEL'),
            (metrics.duration_s, limits.max_duration_s, 'EXCESSIVE_DURATION')):
        if value > maximum:
            return TrajectoryQuality(False, limits.reason_prefix + reason, metrics)
    return TrajectoryQuality(True, None, metrics)
