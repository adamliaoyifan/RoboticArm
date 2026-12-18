"""Pure rigid offset kernel for PR09b held-cargo kinematics."""

import numpy as np
from scipy.spatial.transform import Rotation

_QUAT_NORM_TOL = 1e-6
_F32_MAX = float(np.finfo(np.float32).max)


def _to_float32(arr, name):
    if not np.isfinite(arr).all() or np.any(np.abs(arr) > _F32_MAX):
        raise ValueError(f"nonfinite float32 {name}")
    return np.asarray(arr, dtype=np.float32)


def _vec64(value, width, name):
    raw = np.asarray(value)
    if raw.dtype.kind not in ("f", "i", "u") or raw.shape != (width,):
        raise ValueError(f"invalid {name}")
    out = raw.astype(np.float64, copy=False)
    if not np.isfinite(out).all():
        raise ValueError(f"nonfinite {name}")
    return out


def _rotation(quat_xyzw, name):
    q = _vec64(quat_xyzw, 4, name)
    if abs(float(np.linalg.norm(q)) - 1.0) > _QUAT_NORM_TOL:
        raise ValueError(f"non-unit {name}")
    return Rotation.from_quat(q)


def _tcp_pose(tcp):
    return (
        _vec64(tcp.position_m, 3, "tcp.position_m"),
        _rotation(tcp.orientation_xyzw, "tcp.orientation_xyzw"),
    )


def _tcp_twist(tcp):
    return (
        _vec64(tcp.linear_m_s, 3, "tcp.linear_m_s"),
        _vec64(tcp.angular_rad_s, 3, "tcp.angular_rad_s"),
    )


def _box_pose(pose):
    arr = _vec64(pose, 7, "pose")
    return arr[:3], _rotation(arr[3:], "pose.orientation_xyzw")


class RigidHold:
    """Stateless container-frame rigid offset from TCP to held cargo COM."""

    __slots__ = ("_offset_in_tcp", "_rot_in_tcp")

    def __init__(self, tcp, pose):
        tcp_pos, tcp_rot = _tcp_pose(tcp)
        box_pos, box_rot = _box_pose(pose)
        inv_tcp = tcp_rot.inv()
        offset = inv_tcp.apply(box_pos - tcp_pos).astype(np.float64, copy=True)
        offset.setflags(write=False)
        self._offset_in_tcp = offset
        self._rot_in_tcp = inv_tcp * box_rot

    def sample(self, tcp):
        """Evaluate solver-quantized (pose, twist) at the instantaneous TCP state."""
        tcp_pos, tcp_rot = _tcp_pose(tcp)
        tcp_linear, tcp_angular = _tcp_twist(tcp)

        pos32 = _to_float32(tcp_pos + tcp_rot.apply(self._offset_in_tcp), "position")
        quat32 = _to_float32((tcp_rot * self._rot_in_tcp).as_quat(), "orientation")

        offset = np.subtract(pos32, tcp_pos, dtype=float)
        linear32 = _to_float32(tcp_linear + np.cross(tcp_angular, offset), "linear_velocity")
        angular32 = _to_float32(tcp_angular, "angular_velocity")

        pose = np.concatenate((pos32, quat32))
        twist = np.concatenate((linear32, angular32))
        return pose.tolist(), twist.tolist()
