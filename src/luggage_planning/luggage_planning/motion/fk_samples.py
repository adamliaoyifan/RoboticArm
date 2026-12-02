"""Offline FK sampling for diagnostic geometry; no route graph."""
import math

def _matrix_to_quaternion_xyzw(matrix):
    """3x3 rotation matrix (nested sequence or ndarray) -> unit xyzw."""
    m = [[float(matrix[i][j]) for j in range(3)] for i in range(3)]
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quat = ((m[2][1] - m[1][2]) / scale,
                (m[0][2] - m[2][0]) / scale,
                (m[1][0] - m[0][1]) / scale,
                0.25 * scale)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        scale = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        quat = (0.25 * scale,
                (m[0][1] + m[1][0]) / scale,
                (m[0][2] + m[2][0]) / scale,
                (m[2][1] - m[1][2]) / scale)
    elif m[1][1] > m[2][2]:
        scale = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        quat = ((m[0][1] + m[1][0]) / scale,
                0.25 * scale,
                (m[1][2] + m[2][1]) / scale,
                (m[0][2] - m[2][0]) / scale)
    else:
        scale = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        quat = ((m[0][2] + m[2][0]) / scale,
                (m[1][2] + m[2][1]) / scale,
                0.25 * scale,
                (m[1][0] - m[0][1]) / scale)
    norm = math.sqrt(sum(v * v for v in quat))
    return tuple(v / norm for v in quat)  # type: ignore[return-value]


def make_offline_fk(urdf, tcp_path):
    """q -> (tcp_position, tcp_quaternion_xyzw) in the URDF root frame.

    The returned closure is the FK injected into Section B builders; the
    caller owns which frame the URDF root expresses (world via the scene
    base patch, or base_link).
    """
    def fk(q):
        transform = urdf.tcp(list(q), tcp_path)
        position = (float(transform[0][3]), float(transform[1][3]),
                    float(transform[2][3]))
        return position, _matrix_to_quaternion_xyzw(transform)
    return fk

