"""Continuous container-frame AABB checks against native and simplified occupancy."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Clearance:
    native_clear: bool
    simplified_clear: bool
    unknown_inside: int
    unknown_below: int
    blocked_above: int
    out_of_bounds: bool


@dataclass(frozen=True)
class ClearanceReport:
    nominal: Clearance
    release: Clearance | None


def _check(env, bounds):
    box = np.asarray(bounds, dtype=float)
    if box.shape != (2, 3) or not np.isfinite(box).all() or np.any(box[0] >= box[1]):
        raise ValueError('expected positive finite XYZ extents')
    slices = []
    outside = False
    for axis, count in enumerate(env.active.shape[::-1]):
        edges = env.origin_xyz[axis] + env.resolution_m * np.arange(count + 1)
        if axis == 2:
            edges[-1] = env.ceiling_z
        low, high = box[:, axis]
        outside |= bool(low < edges[0] or high > edges[-1])
        start = max(0, edges.searchsorted(low, side='right') - 1)
        stop = min(count, edges.searchsorted(high, side='left'))
        slices.append(slice(start, stop))
    x, y, z = slices
    region = (z, y, x)
    outside |= not env.active[region].all()
    unknown = (env.states[:, y, x] == 0) & env.active[:, y, x]
    return Clearance(
        not outside and not env.closed[region].any(),
        not outside and not env.blocked[region].any(),
        int(unknown[z].sum()), int(unknown[:z.start].sum()),
        int(env.closed[z.stop:, y, x].sum()), outside)


def clearance_report(envelope, nominal, release=None, *, source):
    """Boxes are (min_xyz, max_xyz) in metres. Missing release is unevaluated."""
    if source != envelope.source:
        raise ValueError('clearance source mismatch')
    return ClearanceReport(_check(envelope, nominal),
                           None if release is None else _check(envelope, release))


def clear_windows(envelope, windows, *, source):
    """Check grid-aligned (x,y,z,width,depth) windows at the bound box height."""
    if source != envelope.source:
        raise ValueError('clearance source mismatch')
    if windows.ndim != 2 or windows.shape[1] != 5 or windows.dtype.kind not in 'iu':
        raise ValueError('expected integer Nx5 grid windows')
    x, y, z, width, depth = windows.astype(np.int64).T
    ny, nx = envelope.lower.shape
    if (np.any(windows < 0) or np.any(windows > max(envelope.active.shape))
            or np.any(width == 0) or np.any(depth == 0)
            or np.any(x + width > nx) or np.any(y + depth > ny)):
        raise ValueError('invalid window footprint')
    clear = np.zeros(len(x), dtype=bool)
    for level in np.unique(z):
        if envelope.origin_xyz[2] + level * envelope.resolution_m + envelope.box_height_m > envelope.ceiling_z:
            continue
        invalid = (envelope.lower > level) | (envelope.upper < level + envelope.required_cells)
        prefix = np.pad(invalid, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        idx = z == level
        i, j = x[idx], y[idx]
        right, end = i + width[idx], j + depth[idx]
        clear[idx] = prefix[end, right] + prefix[j, i] == prefix[j, right] + prefix[end, i]
    return clear
