"""实机代码 (site / real-cell). Not part of the Gazebo simulation stack.

ROS-free MoveJ command profiles. Tests import this without rclpy or CPS.so.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from .cps_parse import as_float_list

HUAYAN_MIN_VELOCITY_DEG = 1.0
S20_MAX_VELOCITY_DEG = 18.0
DEFAULT_COMMAND_ACCEL_DEG = 20.0
MAX_CONTROLLER_LIMIT_FRACTION = 0.8
VEL_ACCEL_MARGIN_DEG = 1.0
SITE_REJECT_ACCEL_DEG = 108.0
BLEND_RADIUS_MM = 5.0
FINAL_BLEND_RADIUS_MM = 0.0

REASON_NONFINITE = "nonfinite"
REASON_TIME_NOT_INCREASING = "time_not_increasing"
REASON_JOINT_LIMIT = "joint_limit"
REASON_ACCEL_BELOW_MIN_VEL_RULE = "accel_below_min_vel_rule"
REASON_CONTROLLER_LIMIT = "controller_limit"
REASON_POINT_COUNT = "point_count"

PREFLIGHT_FAILED_LOG = "Trajectory profile preflight failed before motion"

JOINT_NAMES = tuple(f"elfin_joint{i}" for i in range(1, 7))
# Exact S20.urdf.xacro radians. Rounding to whole degrees widens the envelope.
JOINT_LIMITS_RAD = (
    (-6.28, 6.28), (-3.3158, 0.1745), (-2.9319, 2.9319),
    (-6.28, 6.28), (-6.28, 6.28), (-6.28, 6.28),
)
JOINT_LIMITS_DEG = tuple((math.degrees(lo), math.degrees(hi))
                         for lo, hi in JOINT_LIMITS_RAD)


def intersect_joint_limits_deg(row):
    """HRIF_ReadMaxRange returns six maxima then six minima in ACS degrees."""
    if len(row) not in (12, 24):
        raise ValueError("malformed controller joint range")
    values = as_float_list(row, 12)
    if values is None or not all(map(math.isfinite, values)):
        raise ValueError("unavailable controller joint range")
    limits = tuple((max(lo, values[i+6]), min(hi, values[i]))
                   for i, (lo, hi) in enumerate(JOINT_LIMITS_DEG))
    if any(lo >= hi for lo, hi in limits):
        raise ValueError("empty S20/controller joint range")
    return limits


@dataclass(frozen=True)
class ControllerLimits:
    """Immutable controller readback. Velocity and acceleration are allowances."""
    vel_deg: tuple
    acc_deg: tuple
    joint_limits_deg: tuple = JOINT_LIMITS_DEG
    version: tuple = ()

    def __post_init__(self):
        for field_name in ("vel_deg", "acc_deg"):
            values = parse_joint_limit_row(getattr(self, field_name))
            if values is None:
                raise ValueError(f"invalid controller {field_name}")
            object.__setattr__(self, field_name, tuple(values))
        object.__setattr__(self, "version", tuple(map(str, self.version)))
        bounds = tuple(map(tuple, self.joint_limits_deg))
        if len(bounds) != 6 or any(
                not low <= lo < hi <= high
                for (lo, hi), (low, high) in zip(bounds, JOINT_LIMITS_DEG)):
            raise ValueError("invalid S20 position bounds")
        object.__setattr__(self, "joint_limits_deg", bounds)

    def profile_digest(self, *, default_velocity, max_velocity, acceleration, fraction, backend,
                       strict=False, goal_tolerances_deg=None):
        identity = ("S20/v1", JOINT_LIMITS_RAD, S20_MAX_VELOCITY_DEG,
                    DEFAULT_COMMAND_ACCEL_DEG, VEL_ACCEL_MARGIN_DEG, self.version,
                    self.joint_limits_deg, self.vel_deg, self.acc_deg, default_velocity,
                    max_velocity, acceleration, fraction, backend)
        if strict:
            identity += ("all-knots/v1", 0., 0., "fixed-command-limits")
        if goal_tolerances_deg is not None:
            identity += ("goal-deg", goal_tolerances_deg)
        return hashlib.sha256(json.dumps(identity, allow_nan=False).encode()).hexdigest()


def validate_trajectory(trajectory, joint_limits_deg=JOINT_LIMITS_DEG):
    """Validate every original knot, before resampling or decimation."""
    try:
        if tuple(trajectory.joint_names) != JOINT_NAMES:
            return "Expected canonical S20 joint order"
        if not trajectory.points:
            return "Empty trajectory"
        previous = -1
        for index, point in enumerate(trajectory.points):
            duration = point.time_from_start
            if (type(duration.sec) is not int or type(duration.nanosec) is not int
                    or duration.sec < 0 or not 0 <= duration.nanosec < 10**9):
                return f"Waypoint {index} has invalid time_from_start"
            stamp = duration.sec * 10**9 + duration.nanosec
            if stamp <= previous:
                return "Waypoint times must be strictly increasing"
            previous = stamp
            for field_name in ("positions", "velocities", "accelerations", "effort"):
                values = getattr(point, field_name, ())
                if field_name != "positions" and len(values) == 0:
                    continue
                if len(values) != 6 or not all(
                        not isinstance(v, bool) and math.isfinite(v) for v in values):
                    return f"Waypoint {index} has invalid {field_name}"
            for axis, position in enumerate(point.positions):
                lo, hi = JOINT_LIMITS_RAD[axis]
                lower, upper = joint_limits_deg[axis]
                if not (lo <= position <= hi and lower <= math.degrees(position) <= upper):
                    return f"Waypoint {index} {JOINT_NAMES[axis]} out of limits"
    except (AttributeError, TypeError, ValueError, OverflowError):
        return "Malformed S20 trajectory"
    return None


@dataclass
class WaypointCommand:
    index: int
    joints_deg: List[float]
    vel_deg: float
    accel_deg: float
    radius_mm: float


@dataclass
class ProfileBuild:
    commands: List[WaypointCommand] = field(default_factory=list)
    reason: Optional[str] = None


def parse_joint_limit_row(values: Optional[Sequence], n: int = 6) -> Optional[List[float]]:
    """Six finite positive CPS limit values, or None."""
    if not isinstance(values, (list, tuple)) or len(values) != n or any(
            isinstance(v, bool) for v in values):
        return None
    parsed = as_float_list(values, n)
    if parsed is None:
        return None
    if any(not math.isfinite(x) or x <= 0.0 for x in parsed):
        return None
    return parsed


def duration_to_sec(duration) -> float:
    if duration is None:
        return 0.0
    if isinstance(duration, (int, float)):
        return float(duration)
    sec = float(getattr(duration, "sec", 0.0))
    nanosec = float(getattr(duration, "nanosec", 0.0))
    return sec + nanosec * 1e-9


def max_joint_delta_deg(a: Sequence[float], b: Sequence[float]) -> float:
    n = min(6, len(a), len(b))
    if n <= 0:
        return 0.0
    return max(abs(float(a[i]) - float(b[i])) for i in range(n))


def clamp_command_profile(
    raw_vel_deg: float,
    *,
    command_acceleration_deg: float,
    max_velocity_deg: float,
    min_controller_vel: Optional[float] = None,
    min_controller_acc: Optional[float] = None,
    min_velocity_deg: float = HUAYAN_MIN_VELOCITY_DEG,
    vel_accel_margin_deg: float = VEL_ACCEL_MARGIN_DEG,
) -> Tuple[Optional[float], Optional[float], Optional[str]]:
    """Historical CPS rules only. Hardware calls safe_waypoint_profile first.

    Accel is the configured command value, never vel*1.5 / vel*2. The
    historically rejected 108 deg/s^2 profile is always illegal.
    """
    if not math.isfinite(raw_vel_deg) or not math.isfinite(command_acceleration_deg):
        return None, None, REASON_NONFINITE
    if not math.isfinite(max_velocity_deg):
        return None, None, REASON_NONFINITE

    accel = float(command_acceleration_deg)
    if min_controller_acc is not None:
        if not math.isfinite(min_controller_acc) or min_controller_acc <= 0.0:
            return None, None, REASON_CONTROLLER_LIMIT
        accel = min(accel, float(min_controller_acc))
    if accel >= SITE_REJECT_ACCEL_DEG - 1e-9:
        return None, None, REASON_CONTROLLER_LIMIT
    if accel <= 0.0:
        return None, None, REASON_ACCEL_BELOW_MIN_VEL_RULE

    vel_hi = float(max_velocity_deg)
    if min_controller_vel is not None:
        if not math.isfinite(min_controller_vel) or min_controller_vel <= 0.0:
            return None, None, REASON_CONTROLLER_LIMIT
        vel_hi = min(vel_hi, float(min_controller_vel))

    vel = min(max(float(raw_vel_deg), 0.0), vel_hi)
    max_legal_vel = accel - float(vel_accel_margin_deg)
    if max_legal_vel + 1e-12 < float(min_velocity_deg):
        return None, None, REASON_ACCEL_BELOW_MIN_VEL_RULE
    if vel > max_legal_vel:
        vel = max_legal_vel
    if vel < float(min_velocity_deg):
        vel = float(min_velocity_deg)
        if vel > max_legal_vel + 1e-12:
            return None, None, REASON_ACCEL_BELOW_MIN_VEL_RULE
    return vel, accel, None


def safe_waypoint_profile(
    estimated_velocity_deg, command_acceleration_deg, configured_max_velocity_deg,
    controller_max_velocity_deg, controller_max_acceleration_deg,
    controller_limit_fraction=MAX_CONTROLLER_LIMIT_FRACTION,
) -> Tuple[float, float]:
    """Scalar WayPoint parameters, distinct from planned knot derivatives."""
    fraction = controller_limit_fraction
    if not all(math.isfinite(x) and x > 0 for x in (
            estimated_velocity_deg, command_acceleration_deg,
            configured_max_velocity_deg, fraction)):
        raise ValueError("invalid S20 command parameters")
    if fraction > MAX_CONTROLLER_LIMIT_FRACTION:
        raise ValueError("controller limit fraction exceeds safety maximum")
    velocity = parse_joint_limit_row(controller_max_velocity_deg)
    acceleration = parse_joint_limit_row(controller_max_acceleration_deg)
    if velocity is None:
        raise ValueError("controller velocity limits are unavailable")
    if acceleration is None:
        raise ValueError("controller acceleration limits are unavailable")
    cap = min(configured_max_velocity_deg, S20_MAX_VELOCITY_DEG, fraction * min(velocity))
    if min(estimated_velocity_deg, cap) < HUAYAN_MIN_VELOCITY_DEG:
        raise ValueError("below Huayan minimum velocity")
    vel, acc, reason = clamp_command_profile(
        estimated_velocity_deg, max_velocity_deg=cap,
        command_acceleration_deg=min(command_acceleration_deg, DEFAULT_COMMAND_ACCEL_DEG),
        min_controller_acc=fraction * min(acceleration))
    if reason:
        raise ValueError(reason)
    if vel > acc - VEL_ACCEL_MARGIN_DEG:
        raise ValueError(REASON_ACCEL_BELOW_MIN_VEL_RULE)
    return vel, acc


def estimate_raw_velocity_deg(
    *,
    point_velocities_rad: Optional[Sequence[float]],
    joints_deg: Sequence[float],
    next_joints_deg: Optional[Sequence[float]],
    dt_s: Optional[float],
    default_velocity_deg: float,
    max_velocity_deg: float,
) -> float:
    """Unsigned command speed before accel-margin clamp."""
    fallback = max(HUAYAN_MIN_VELOCITY_DEG, float(default_velocity_deg))
    hi = float(max_velocity_deg)

    def _clip(vel: float) -> float:
        return max(HUAYAN_MIN_VELOCITY_DEG, min(float(vel), hi))

    if point_velocities_rad:
        max_vel = max(abs(math.degrees(v)) for v in point_velocities_rad)
        if max_vel > 0.0 and math.isfinite(max_vel):
            return _clip(max_vel)
    if next_joints_deg is not None and dt_s is not None and dt_s > 1e-6:
        vel = max_joint_delta_deg(next_joints_deg, joints_deg) / dt_s
        if vel > 0.0 and math.isfinite(vel):
            return _clip(vel)
    return fallback


def validate_times_s(times_s: Sequence[float]) -> Optional[str]:
    if not times_s:
        return REASON_POINT_COUNT
    if times_s[0] < 0:
        return REASON_TIME_NOT_INCREASING
    for t in times_s:
        if not math.isfinite(float(t)):
            return REASON_NONFINITE
    for i in range(1, len(times_s)):
        if float(times_s[i]) <= float(times_s[i - 1]):
            return REASON_TIME_NOT_INCREASING
    return None


def validate_joints_deg(
    joints_deg: Sequence[Sequence[float]],
    joint_limits_deg: Sequence[Tuple[float, float]] = JOINT_LIMITS_DEG,
) -> Optional[str]:
    if not joints_deg:
        return REASON_POINT_COUNT
    for q in joints_deg:
        if len(q) != 6:
            return REASON_POINT_COUNT
        for idx in range(6):
            if isinstance(q[idx], (bool, str, bytes)):
                return REASON_NONFINITE
            val = float(q[idx])
            if not math.isfinite(val):
                return REASON_NONFINITE
            lo, hi = joint_limits_deg[idx]
            if val < lo or val > hi:
                return REASON_JOINT_LIMIT
    return None


def build_waypoint_profiles(
    joints_deg: Sequence[Sequence[float]],
    times_s: Sequence[float],
    kept: Sequence[int],
    *,
    point_velocities_rad: Optional[Sequence[Optional[Sequence[float]]]] = None,
    joint_limits_deg: Sequence[Tuple[float, float]] = JOINT_LIMITS_DEG,
    command_acceleration_deg: float = DEFAULT_COMMAND_ACCEL_DEG,
    max_velocity_deg: float = S20_MAX_VELOCITY_DEG,
    default_velocity_deg: float = S20_MAX_VELOCITY_DEG,
    controller_limits: Optional[ControllerLimits] = None,
    controller_limit_fraction: float = MAX_CONTROLLER_LIMIT_FRACTION,
    strict: bool = False,
    blend_radius_mm: float = BLEND_RADIUS_MM,
    final_blend_radius_mm: float = FINAL_BLEND_RADIUS_MM,
) -> ProfileBuild:
    """Build every kept MoveJ command, or a fail-closed reason with no commands."""
    if not kept or len(joints_deg) != len(times_s):
        return ProfileBuild(reason=REASON_POINT_COUNT)
    time_reason = validate_times_s(times_s)
    if time_reason:
        return ProfileBuild(reason=time_reason)
    joint_reason = validate_joints_deg(joints_deg, joint_limits_deg)
    if joint_reason:
        return ProfileBuild(reason=joint_reason)
    if any(i < 0 or i >= len(joints_deg) or i >= len(times_s) for i in kept):
        return ProfileBuild(reason=REASON_POINT_COUNT)

    if controller_limits is None:
        return ProfileBuild(reason=REASON_CONTROLLER_LIMIT)
    if validate_joints_deg(joints_deg, controller_limits.joint_limits_deg):
        return ProfileBuild(reason=REASON_JOINT_LIMIT)
    if strict:
        if list(kept) != list(range(len(joints_deg))):
            return ProfileBuild(reason=REASON_POINT_COUNT)
        # The registered profile fixes both command scalars for the whole leg.
        # WayPoint has no per-knot ROS timestamp argument.
        try:
            velocity, acceleration = safe_waypoint_profile(
                max_velocity_deg, command_acceleration_deg, max_velocity_deg,
                controller_limits.vel_deg, controller_limits.acc_deg, controller_limit_fraction)
        except ValueError as exc:
            return ProfileBuild(reason=str(exc))
        return ProfileBuild(commands=[
            WaypointCommand(i, list(row), velocity, acceleration, 0.)
            for i, row in enumerate(joints_deg)])
    commands: List[WaypointCommand] = []
    for k, i in enumerate(kept):
        is_last = k == len(kept) - 1
        next_i = kept[k + 1] if not is_last else None
        next_deg = joints_deg[next_i] if next_i is not None else None
        dt = (times_s[next_i] - times_s[i]) if next_i is not None else None
        pt_vel = None
        if point_velocities_rad is not None and i < len(point_velocities_rad):
            pt_vel = point_velocities_rad[i]
        raw_vel = estimate_raw_velocity_deg(
            point_velocities_rad=pt_vel,
            joints_deg=joints_deg[i],
            next_joints_deg=next_deg,
            dt_s=dt,
            default_velocity_deg=default_velocity_deg,
            max_velocity_deg=max_velocity_deg,
        )
        try:
            vel, accel = safe_waypoint_profile(
                raw_vel, command_acceleration_deg, max_velocity_deg,
                controller_limits.vel_deg, controller_limits.acc_deg,
                controller_limit_fraction)
        except ValueError as exc:
            return ProfileBuild(reason=str(exc))
        radius = final_blend_radius_mm if is_last else blend_radius_mm
        commands.append(
            WaypointCommand(
                index=int(i),
                joints_deg=[float(x) for x in joints_deg[i][:6]],
                vel_deg=float(vel),
                accel_deg=float(accel),
                radius_mm=float(radius),
            )
        )
    return ProfileBuild(commands=commands)
