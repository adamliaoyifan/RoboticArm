"""One conservative free interval per column of a bound sensor volume."""
from dataclasses import dataclass
import hashlib
import json
import math

import numpy as np


def _immutable(array):
    return np.frombuffer(array.tobytes(), dtype=array.dtype).reshape(array.shape)


@dataclass(frozen=True, eq=False)
class HeightEnvelope:
    source: str
    digest: str
    origin_xyz: tuple
    resolution_m: float
    ceiling_z: float
    box_height_m: float
    required_cells: int
    lower: np.ndarray
    upper: np.ndarray
    has_clearance: np.ndarray
    added: np.ndarray
    blocked: np.ndarray
    active: np.ndarray
    states: np.ndarray
    closed: np.ndarray

    def z_m(self, boundary):
        return np.minimum(self.ceiling_z, self.origin_xyz[2] + self.resolution_m * boundary)


def build_height_envelope(*, source, active, states, closed, origin_xyz,
                          resolution_m, ceiling_z, box_height_m, slit_m=0.04, version=1):
    """Accept validated native identity and ZYX masks after slit closure.

    Unknown (0) and occupied (2) must already be blocked in the active hull.
    Added cells are collision constraints only. Never use them as support.
    """
    if not isinstance(source, str) or not source.strip() or type(version) is not int or version != 1:
        raise ValueError('missing source or unsupported envelope version')
    arrays = (active, states, closed)
    if (any(not isinstance(a, np.ndarray) or a.ndim != 3 for a in arrays)
            or not min(active.shape) or states.shape != active.shape or closed.shape != active.shape
            or active.dtype != bool or closed.dtype != bool or states.dtype != np.uint8
            or states.max() > 2 or np.any(closed & ~active)
            or np.any(active & (states != 1) & ~closed)):
        raise ValueError('invalid native volume or closure')
    origin = tuple(map(float, origin_xyz))
    res, roof, height, slit = map(float, (resolution_m, ceiling_z, box_height_m, slit_m))
    nz, ny, nx = active.shape
    if (len(origin) != 3 or not all(map(math.isfinite, (*origin, res, roof, height, slit)))
            or res <= 0 or height <= 0 or slit < 0
            or not origin[2] + (nz - 1) * res < roof <= origin[2] + nz * res):
        raise ValueError('invalid volume geometry or box height')
    required = math.ceil(height / res)
    params = (version, 'longest-lowest-above-occupied', source, active.shape,
              origin, res, roof, height, slit)
    digest = hashlib.sha256(json.dumps(params, separators=(',', ':')).encode())
    active, states, closed = map(_immutable, arrays)
    for array in (active, states, closed):
        digest.update(array)

    lower = np.zeros((ny, nx), np.int32)
    best = np.zeros_like(lower)
    run = np.zeros_like(lower)
    for z in range(nz):
        # A higher occupied cell invalidates every earlier interval.
        best[active[z] & (states[z] == 2)] = 0
        run += 1
        run[~active[z] | closed[z]] = 0
        improved = run > best
        lower[improved] = z + 1 - run[improved]
        best[improved] = run[improved]
    valid = best >= required
    lower[~valid] = 0
    best[~valid] = 0
    upper = lower + best
    z = np.arange(nz, dtype=np.int32)[:, None, None]
    blocked = active & ((z < lower) | (z >= upper))
    added = blocked & ~closed
    return HeightEnvelope(source, digest.hexdigest(), origin, res, roof, height, required,
                          *map(_immutable, (lower, upper, valid, added, blocked)), active, states, closed)
