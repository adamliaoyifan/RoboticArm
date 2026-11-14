"""Read-only native-cell preparation for measured physical rays.

Usable-volume faces delimit map authority, not sensor returns. Ordinary measured
hits inside that authority stay hits. Free evidence stops before the endpoint
cell, including a calibrated structure endpoint; missing rays create nothing.
"""
import math
import numpy as np
from luggage_description.container_geometry_batch import contains_points, segment_hull_intervals


def _cell(point):
    return tuple(math.floor(float(v)) for v in point)


def _flat(cell, shape):
    return cell[0]+shape[0]*(cell[1]+shape[1]*cell[2])


def _inside(cell, shape):
    return all(0 <= v < n for v, n in zip(cell, shape))


def measured_free_cells(origin, endpoint, shape, active):
    """DDA in native grid coordinates, without endpoint or zero-length cells.

    Grid coordinates are dimensionless, not rounded physical coordinates. Clip
    only traversal bounds; the original endpoint key still controls termination.
    Ties advance every tied axis and do not invent corner-touch free evidence.
    """
    direction = [float(b-a) for a, b in zip(origin, endpoint)]
    if not any(direction):
        return set()
    near, far = 0., 1.
    for start, delta, size in zip(origin, direction, shape):
        if delta == 0:
            if not 0 <= start < size:
                return set()
            continue
        first, last = sorted((-float(start)/delta, (size-float(start))/delta))
        near, far = max(near, first), min(far, last)
    if near >= far:
        return set()
    entry = [min(float(n), max(0., float(a)+near*d))
             for a, d, n in zip(origin, direction, shape)]
    cell = [math.floor(v)-(1 if d < 0 and v == math.floor(v) else 0)
            for v, d in zip(entry, direction)]
    end_cell = _cell(endpoint)
    steps = [1 if d > 0 else -1 if d < 0 else 0 for d in direction]
    crossings = [((c+1 if d > 0 else c)-float(a))/d if d else math.inf
                 for c, d, a in zip(cell, direction, origin)]
    intervals = [abs(1./d) if d else math.inf for d in direction]
    result = set()
    while _inside(cell, shape):
        crossing = min(crossings)
        if min(crossing, far) > near and tuple(cell) != end_cell:
            index = _flat(cell, shape)
            if active[index]:
                result.add(index)
        if crossing >= far:
            break
        for axis in range(3):
            if crossings[axis] == crossing:
                cell[axis] += steps[axis]
                crossings[axis] += intervals[axis]
        near = max(near, crossing)
    return result


def prepare_physical_grid_rays(mapper, points, origin, structure_terminal=None):
    """Return hit records/free indices and diagnostics without writing the map."""
    points = np.asarray(points, dtype=float).reshape((-1, 3))
    origin = np.asarray(origin, dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError('PHYSICAL_ORIGIN_INVALID')
    labels = np.zeros(len(points), dtype=bool)
    if structure_terminal is not None:
        labels = np.asarray(structure_terminal)
        if labels.shape != (len(points),) or not np.isin(labels, (0, 1)).all():
            raise ValueError('STRUCTURE_TERMINALS_INVALID')
    finite = np.isfinite(points).all(axis=1) & np.any(points != origin, axis=1)
    points, labels = points[finite], labels[finite]
    local = np.array([mapper._world_to_local(*p) for p in points]).reshape((-1, 3))
    local_origin = np.asarray(mapper._world_to_local(*origin))
    halves = np.asarray((mapper.inner_l, mapper.inner_w, mapper.inner_h))*.5
    grid_points = (local+halves)/mapper.resolution
    grid_origin = (local_origin+halves)/mapper.resolution
    container_points = local.copy()
    container_points[:, 2] += (mapper._hull.floor_z+mapper._hull.ceiling_z)*.5
    container_origin = local_origin.copy()
    container_origin[2] += (mapper._hull.floor_z+mapper._hull.ceiling_z)*.5
    inside = contains_points(mapper._hull, container_points)
    shape = (mapper.nx, mapper.ny, mapper.nz)
    hits = {}
    for point, grid_point, ordinary in zip(points, grid_points, inside & ~labels.astype(bool)):
        cell = _cell(grid_point)
        if ordinary and _inside(cell, shape):
            index = _flat(cell, shape)
            if mapper._active[index]:
                hits[index] = (*point, 0, 0)
    near, far, intersects = segment_hull_intervals(mapper._hull, container_origin, container_points)
    selected = np.flatnonzero(intersects & (np.maximum(near, 0.) < np.minimum(far, 1.)))
    admitted = len(selected)
    if mapper.max_raycast_points and admitted > mapper.max_raycast_points:
        stride = int(math.ceil(admitted/mapper.max_raycast_points))
        selected = selected[mapper._depth_ray_phase % stride::stride]
    misses = set()
    for i in selected:
        misses.update(measured_free_cells(grid_origin, grid_points[i], shape, mapper._active))
    misses.difference_update(hits)
    return hits, misses, dict(rays=len(selected), rays_admitted=admitted,
        rays_sampled=len(selected), hits=len(hits), free_voxels=len(misses),
        rejected=len(finite)-int(finite.sum()), observed_points=[p[:3] for p in hits.values()])
