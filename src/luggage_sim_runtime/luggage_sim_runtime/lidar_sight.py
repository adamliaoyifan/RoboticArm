"""Observed shadows for ranking. No free evidence or motion authority."""
import numpy as np


def _rays(occupied, eyes, keys):
    """Traverse a batch of clipped segments in grid coordinates, XYZ keys."""
    dims = np.asarray(occupied.shape[::-1])
    delta = keys + .5 - eyes
    step = np.sign(delta).astype(int)
    parallel = step == 0
    direction = np.where(parallel, 1., delta)
    near = (np.where(step > 0, 0, dims) - eyes) / direction
    far = (np.where(step > 0, dims, 0) - eyes) / direction
    enter = np.maximum(np.max(np.where(parallel, -np.inf, near), axis=1), 0.)
    leave = np.minimum(np.min(np.where(parallel, np.inf, far), axis=1), 1.)
    outside = np.any(parallel & ((eyes < 0) | (eyes >= dims)), axis=1)
    start = eyes + enter[:, None]*delta
    cell = np.clip(np.floor(start).astype(int), 0, dims-1)
    active = (enter < leave) & ~outside
    blocked = np.zeros(len(keys), dtype=bool)
    for _ in range(int(dims.sum())):
        active &= np.any(cell != keys, axis=1)
        rows = np.flatnonzero(active)
        if not len(rows):
            break
        xyz = cell[rows]
        blocked[rows] = occupied[tuple(xyz.T[::-1])]
        # Simultaneous crossings touch an edge, never enter its neighbours.
        crossing = (xyz + (step[rows] > 0) - eyes[rows]) / direction[rows]
        crossing[parallel[rows]] = np.inf
        first = crossing.min(axis=1)
        advance = crossing <= first[:, None] + 1e-12
        cell[rows] += advance * step[rows]
        active[rows] = ~blocked[rows] & (first < leave[rows]) & np.all(
            (cell[rows] >= 0) & (cell[rows] < dims), axis=1)
    return ~blocked


def visible_through_occ(volume, eye_container, target_keys):
    """Only preceding active OCCUPIED voxels veto a predicted line of sight."""
    dims = volume.dimensions_xyz
    states = np.frombuffer(volume.states, dtype=np.uint8).reshape(dims[::-1])
    occupied = (states == 2) & np.asarray(volume.active, bool).reshape(states.shape)
    eyes = np.asarray(eye_container, float)
    keys = np.asarray(target_keys)
    if not np.isfinite(volume.resolution_m) or volume.resolution_m <= 0:
        raise ValueError("INVALID_LIDAR_GRID_RESOLUTION")
    if (eyes.ndim not in (1, 2) or eyes.shape[-1] != 3 or not np.isfinite(eyes).all()
            or keys.ndim != 2 or keys.shape[1] != 3 or not np.issubdtype(keys.dtype, np.integer)):
        raise ValueError('INVALID_LIDAR_SIGHTLINE')
    grid = (np.atleast_2d(eyes) - volume.origin_container) / volume.resolution_m
    result = np.empty((len(grid), len(keys)), bool)
    for i, eye in enumerate(grid):
        result[i] = _rays(occupied, np.broadcast_to(eye, keys.shape), keys)
    return result[0] if eyes.ndim == 1 else result
