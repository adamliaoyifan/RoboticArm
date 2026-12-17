"""Controller sampling and shared scene constants for native certification.

joint_operation.certification submits the resulting samples to ValidateRouteV2.
"""
from typing import List, Tuple

from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS

PAYLOAD_OBJECT_ID = "cert-payload"
#: [ST09-I] the suction interface the payload physically seals against.
#: Deliberately NOT the camera/mount/eef neighbourhood: links outside
#: the seal stay fully collision-checked.
SUCTION_INTERFACE_TOUCH_LINKS = (
    "suction_panel", "suction_contact_frame")
#: Declared structure allowances of the frozen scene (the robot base
#: plate rests on its own pedestal stand — a bolted pair, not an
#: obstacle). Recorded separately from measured distances; never a
#: blanket relaxation.
DECLARED_STRUCTURE_PAIRS = (
    ("elfin_base", "robot_pedestal"),)


def sample_grid(trajectory) -> List[float]:
    """C's subdivision grid, interval-major, endpoints included.

    Index-parity oracle: the certifier requests samples in exactly this
    order (``subdivisions + 1`` per interval), duplicate knot entries
    included, so the adapter must answer this precise index sequence.
    """
    times: List[float] = []
    stamps = [int(stamp) for stamp in trajectory.time_from_start_ns]
    for t0, t1 in zip(stamps, stamps[1:]):
        dt = t1 - t0
        subdivisions = max(1, int((dt + MAX_CERT_SAMPLE_DT_NS - 1)
                                  // MAX_CERT_SAMPLE_DT_NS))
        for step in range(subdivisions + 1):
            times.append(t0 + dt * (step / subdivisions))
    if not times and stamps:
        times.append(float(stamps[0]))
    return times


def _quintic_row(left, right, velocity_l, velocity_r, accel_l, accel_r,
                 s, dt):
    """Quintic Hermite position row at normalized ``s`` in [0, 1]."""
    s2 = s * s
    s3 = s2 * s
    s4 = s3 * s
    s5 = s4 * s
    h_left = 1 - 10 * s3 + 15 * s4 - 6 * s5
    h_right = 10 * s3 - 15 * s4 + 6 * s5
    h_vl = s - 6 * s3 + 8 * s4 - 3 * s5
    h_vr = -4 * s3 + 7 * s4 - 3 * s5
    h_al = 0.5 * (s2 - 3 * s3 + 3 * s4 - s5)
    h_ar = 0.5 * (s3 - 2 * s4 + s5)
    return tuple(
        left[j] * h_left + right[j] * h_right
        + velocity_l[j] * dt * h_vl + velocity_r[j] * dt * h_vr
        + accel_l[j] * dt * dt * h_al + accel_r[j] * dt * dt * h_ar
        for j in range(len(left)))


def _cubic_row(left, right, velocity_l, velocity_r, s, dt):
    """Cubic Hermite position row (positions + velocities only)."""
    s2 = s * s
    s3 = s2 * s
    h_left = 2 * s3 - 3 * s2 + 1
    h_right = -2 * s3 + 3 * s2
    h_vl = s3 - 2 * s2 + s
    h_vr = s3 - s2
    return tuple(
        left[j] * h_left + right[j] * h_right
        + velocity_l[j] * dt * h_vl + velocity_r[j] * dt * h_vr
        for j in range(len(left)))


def interpolated_positions(trajectory) -> Tuple[Tuple[float, ...], ...]:
    """Positions on C's grid under the controller's interpolation.

    Joint Trajectory Controller (humble, default ``splines``)
    interpolates each knot interval through the boundary derivatives
    the trajectory itself carries: quintic when velocities AND
    accelerations are present, cubic with velocities only, linear
    otherwise. Certifying linear samples of a spline-tracked leg would
    miss mid-segment excursions, so the same rule is mirrored here.
    """
    positions = trajectory.positions
    velocities = trajectory.velocities
    accelerations = trajectory.accelerations
    stamps = [int(stamp) for stamp in trajectory.time_from_start_ns]
    rows: List[Tuple[float, ...]] = []
    for index in range(len(positions) - 1):
        left, right = positions[index], positions[index + 1]
        t0, t1 = stamps[index], stamps[index + 1]
        dt_ns = t1 - t0
        dt = dt_ns / 1e9  # seconds: the derivative boundary terms
        subdivisions = max(1, int((dt_ns + MAX_CERT_SAMPLE_DT_NS - 1)
                                  // MAX_CERT_SAMPLE_DT_NS))
        has_velocity = len(velocities) > index + 1
        has_accel = len(accelerations) > index + 1
        velocity_l = list(velocities[index]) if has_velocity else None
        velocity_r = list(velocities[index + 1]) if has_velocity else None
        accel_l = list(accelerations[index]) if (
            has_accel and len(accelerations[index]) == len(left)) else None
        accel_r = list(accelerations[index + 1]) if (
            has_accel and len(accelerations[index + 1]) == len(right)) \
            else None
        for step in range(subdivisions + 1):
            s = step / subdivisions
            if velocity_l is not None and accel_l is not None \
                    and accel_r is not None:
                row = _quintic_row(left, right, velocity_l, velocity_r,
                                   accel_l, accel_r, s, dt)
            elif velocity_l is not None:
                row = _cubic_row(left, right, velocity_l, velocity_r, s,
                                 dt)
            else:
                row = tuple(a + (b - a) * s for a, b in zip(left, right))
            rows.append(row)
    if not rows and positions:
        rows.append(tuple(float(v) for v in positions[0]))
    return tuple(rows)


def sample_states(trajectory) -> Tuple[Tuple[float, ...], ...]:
    """C-parity sampled states (controller interpolation), public form.

    Kept as the module's sampling oracle: the parity test pins the
    index alignment against the certifier's own iteration.
    """
    return interpolated_positions(trajectory)


def _attach_payload_scene(payload):
    """The carrying attach diff through the ONE shared construction."""
    from luggage_planning.motion.planning_scene_client import build_attach_scene

    return build_attach_scene(
        PAYLOAD_OBJECT_ID,
        list(payload.t_tcp_box_translation),
        list(payload.t_tcp_box_quaternion_xyzw),
        list(payload.dimensions_wdh),
        "suction_contact_frame",
        touch_links=SUCTION_INTERFACE_TOUCH_LINKS)
