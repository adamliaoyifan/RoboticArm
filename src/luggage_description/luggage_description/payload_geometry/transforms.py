"""Pure rigid transforms shared by attachment consumers (xyzw)."""
import math
from typing import Sequence, Tuple
from ._base import ContractViolation

def _q_mul(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float, float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _q_conj(q: Sequence[float]) -> Tuple[float, float, float, float]:
    x, y, z, w = q
    return (-x, -y, -z, w)


def _q_normalize(q: Sequence[float]) -> Tuple[float, float, float, float]:
    norm = math.sqrt(sum(v * v for v in q))
    if norm == 0.0 or not math.isfinite(norm):
        raise ContractViolation("quaternion: zero/non-finite norm")
    return tuple(v / norm for v in q)  # type: ignore[return-value]


def rotate_vector(q_xyzw: Sequence[float], v: Sequence[float]) -> Tuple[float, float, float]:
    """Rotate ``v`` by unit quaternion ``q_xyzw``."""
    qv = _q_mul(_q_mul(tuple(q_xyzw), (v[0], v[1], v[2], 0.0)), _q_conj(tuple(q_xyzw)))
    return (qv[0], qv[1], qv[2])


def compose_transform(
    t1: Sequence[float], q1: Sequence[float], t2: Sequence[float], q2: Sequence[float]
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """(t1, q1) then (t2, q2): world <- a <- b composition."""
    q = _q_normalize(_q_mul(tuple(q1), tuple(q2)))
    rotated = rotate_vector(q1, t2)
    t = (t1[0] + rotated[0], t1[1] + rotated[1], t1[2] + rotated[2])
    return t, q  # type: ignore[return-value]


def invert_transform(
    t: Sequence[float], q: Sequence[float]
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Inverse rigid transform: b <- a from a <- b."""
    qi = _q_conj(_q_normalize(tuple(q)))
    ti = rotate_vector(qi, (-t[0], -t[1], -t[2]))
    return ti, qi


def transform_point(
    t: Sequence[float], q: Sequence[float], p: Sequence[float]
) -> Tuple[float, float, float]:
    """Map point ``p`` (b coords) into a coords through T_a_b = (t, q)."""
    r = rotate_vector(q, p)
    return (t[0] + r[0], t[1] + r[1], t[2] + r[2])


