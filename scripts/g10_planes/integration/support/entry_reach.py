"""Read-only S20 release geometry. Only a strict separation proves exclusion."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import PlacementRotation
from luggage_planning.joint_operation.place_targets import placement_waypoints
from luggage_planning.motion.offline_ik import JOINTS, Urdf
from luggage_planning.placement_prior.contracts import Transform


# Keep equality and the archived sweep's one-nanometre roundoff band.
ROUND_OFF_M = 1e-9


@dataclass(frozen=True)
class ReachModel:
    """World J1, arm length bound and the possible J5 circle in the TCP frame."""
    joint1_m: np.ndarray
    upper_m: float
    circle_center_m: np.ndarray
    circle_axis: np.ndarray
    radius_m: float

    @classmethod
    def from_urdf(cls, urdf: Urdf | None):
        """Return no proof for a missing chain or one outside the S20 assumptions."""
        if (urdf is None or urdf.root_link != 'world'
                or any(name not in urdf.joints for name in JOINTS)):
            return None
        path = urdf.path_to('suction_contact_frame')
        if not all(name in path for name in JOINTS):
            return None
        start = path.index(JOINTS[0])
        end = start + len(JOINTS)
        if path[start:end] != JOINTS or any(
                urdf.joints[name]['type'] != 'fixed' for name in path[:start] + path[end:]):
            return None
        joints = [urdf.joints[name] for name in JOINTS]
        z = np.array([0., 0., 1.])
        if any(j['type'] != 'revolute' or not np.array_equal(j['axis'], z) for j in joints):
            return None
        _, j2, j3, j4, j5, j6 = joints
        if any(not np.allclose(j['rot'][:, 2], z, rtol=0, atol=np.finfo(float).eps)
               for j in (j3, j4)):
            return None

        # J2, J3 and J4 are parallel. Axial offsets add exactly. In the
        # perpendicular plane the sum of the link lengths bounds any folding.
        axis2 = j2['rot'][:, 2]
        axial = j2['xyz'] @ axis2
        radial = np.linalg.norm(j2['xyz'] - axial * axis2)
        for joint in (j3, j4, j5):
            axial += joint['xyz'][2]
            radial += np.linalg.norm(joint['xyz'][:2])

        zero = np.zeros(6)
        joint1 = urdf.tcp(zero, path[:start + 1])[:3, 3]
        tcp_from_six = np.linalg.solve(urdf.tcp(zero, path), urdf.tcp(zero, path[:end]))
        # J6 can spin freely in this relaxation. Its offset from J5 has
        # a fixed component along the spin axis and a rotating radial part.
        axis6 = j6['rot'][:, 2]
        along = j6['xyz'] @ axis6
        radius = np.linalg.norm(j6['xyz'] - along * axis6)
        center = tcp_from_six[:3, 3] - along * tcp_from_six[:3, 2]
        return cls(joint1, math.hypot(axial, radial), center, tcp_from_six[:3, 2], radius)


@dataclass(frozen=True)
class ReachBatch:
    """One row per input, in order, for one directed release. Distances are metres."""
    tool_xyz_m: np.ndarray
    tool_quaternion_xyzw: tuple | None
    nominal_m: np.ndarray
    allowance_m: np.ndarray
    lower_m: np.ndarray
    upper_m: float
    excluded: np.ndarray
    reason: np.ndarray

    @property
    def gap_m(self):
        return self.lower_m - self.upper_m


def _unknown(xyz, quaternion, reason):
    n = len(xyz)
    unknown = np.full(n, np.nan)
    return ReachBatch(xyz, quaternion, unknown, unknown, unknown, math.nan,
                      np.zeros(n, dtype=bool), np.full(n, reason, dtype=object))


def tool_reach(model: ReachModel | None, tool_xyz_m, tool_quaternion_xyzw, *,
               position_tolerance_m=0., orientation_tolerance_rad=0.) -> ReachBatch:
    """Bound J1 to J5 for N world TCP positions and one TCP orientation.

    Tolerances are Euclidean position radius and rotation angle about the TCP.
    An unexcluded target remains unresolved, including after an IK timeout.
    """
    xyz = np.asarray(tool_xyz_m, dtype=float)
    if model is None:
        return _unknown(xyz, tool_quaternion_xyzw, 'missing_model')
    quaternion = np.asarray(tool_quaternion_xyzw, dtype=float)
    if quaternion.shape != (4,) or not abs(quaternion @ quaternion - 1.) <= 1e-6:
        return _unknown(xyz, None, 'missing_orientation')
    rotation = Rotation.from_quat(tool_quaternion_xyzw)
    axis = rotation.apply(model.circle_axis)
    delta = xyz + rotation.apply(model.circle_center_m) - model.joint1_m
    axial = delta @ axis
    radial = np.linalg.norm(delta - axial[:, None] * axis, axis=1)
    nominal = np.hypot(axial, radial - model.radius_m)

    # Every point of the circle moves by at most the translation radius plus
    # a chord of the sphere enclosing it about the TCP. This also bounds how
    # much the distance to the nearest point can decrease.
    angle = np.asarray(orientation_tolerance_rad, dtype=float)
    position = np.asarray(position_tolerance_m, dtype=float)
    lever = np.linalg.norm(model.circle_center_m) + model.radius_m
    budget = position + 2 * lever * np.sin(np.minimum(angle, np.pi) / 2)
    valid = (position >= 0) & (angle >= 0) & np.isfinite(angle) & np.isfinite(budget)
    allowance = np.broadcast_to(np.where(valid, budget, np.nan), nominal.shape)
    lower = np.maximum(nominal - allowance, 0.)
    finite = np.isfinite(lower) & np.isfinite(model.upper_m)
    excluded = finite & (lower > model.upper_m + ROUND_OFF_M)
    reason = np.full(len(xyz), 'undetermined', dtype=object)
    reason[~finite] = 'incomplete_bounds'
    reason[excluded] = 'excluded_by_length'
    return ReachBatch(xyz, tuple(tool_quaternion_xyzw), nominal, allowance, lower,
                      model.upper_m, excluded, reason)


def release_reach(model: ReachModel | None, world_from_container: Transform,
                  rotation: PlacementRotation, wdh, tcp_from_box: Transform, centers_m, *,
                  height_range_m=None, position_tolerance_m=0.,
                  orientation_tolerance_rad=0.) -> ReachBatch:
    """Check N settled container XYZ centres with one frozen pickup transform.

    height_range_m=(low, high) bounds centre Z in the container, per row or
    scalar. Omit it only for exact heights. Pose tolerances apply to the TCP.
    Evaluate every allowed direction separately before excluding a window.
    """
    centers = np.asarray(centers_m, dtype=float)
    if (rotation is None or rotation.yaw is None or not math.isfinite(rotation.yaw)
            or rotation.depth_up is None):
        return _unknown(np.full_like(centers, np.nan), None, 'missing_orientation')
    if world_from_container is None or tcp_from_box is None:
        return _unknown(np.full_like(centers, np.nan), None, 'missing_transform')

    # Translation commutes with the fixed release shift and attachment. Build
    # the actual waypoint once at the container origin, then translate each row.
    origin = Transform((0., 0., 0.), rotation.quaternion())
    _, _, tool, _, _ = placement_waypoints(
        world_from_container, origin, tcp_from_box.inverse(),
        measured_height=rotation.extents(wdh)[2], depth_up=rotation.depth_up)
    world = Rotation.from_quat(world_from_container.quaternion_xyzw)
    xyz = world.apply(centers) + tool.translation
    if height_range_m is not None:
        low, high = (np.asarray(v, dtype=float) for v in height_range_m)
        z = centers[:, 2]
        radius = np.maximum(z - low, high - z)
        position = np.asarray(position_tolerance_m, dtype=float)
        position_tolerance_m = np.where((low <= high) & (position >= 0),
                                        position + radius, np.nan)
    return tool_reach(model, xyz, tool.quaternion_xyzw,
                      position_tolerance_m=position_tolerance_m,
                      orientation_tolerance_rad=orientation_tolerance_rad)
