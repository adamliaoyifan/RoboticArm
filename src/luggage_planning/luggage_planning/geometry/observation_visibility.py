"""ROS-free startup-view predictions; never occupancy or collision authority.

Coordinates here are WORLD coordinates. A visible target only ranks an intent:
it is not a measured miss ray, free voxel, support or motion permission. Portal
clipping and opaque geometry reduce false visibility; real clutter, material
and finite sensor sampling can still reduce actual observation.
"""
import numpy as np


def points_array(values, *, name):
    points = np.asarray(values, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.all(np.isfinite(points)):
        raise ValueError('STARTUP_VISIBILITY_INVALID_' + name)
    return points


def origin_array(value):
    origin = np.asarray(value, dtype=float)
    if origin.shape != (3,) or not np.all(np.isfinite(origin)):
        raise ValueError('STARTUP_VISIBILITY_INVALID_ORIGIN')
    return origin


def through_aperture(origin_world, targets_world, corners_world, axes_world):
    """A segment must enter the open interior of the calibrated opening.

    Axes are outward normal, lateral, up. Edge tangencies and targets ending
    before/on the opening are not positive-length observations inside the ULD.
    This geometric classification adds no packing or collision margin.
    """
    origin = origin_array(origin_world)
    targets = points_array(targets_world, name='TARGETS')
    corners = points_array(corners_world, name='APERTURE')
    axes = np.asarray(axes_world, dtype=float)
    if (corners.shape != (4, 3) or axes.shape != (3, 3)
            or not np.all(np.isfinite(axes))
            or not np.allclose(axes @ axes.T, np.eye(3), atol=1e-9, rtol=0)):
        raise ValueError('STARTUP_VISIBILITY_INVALID_APERTURE')
    normal, lateral, up = axes
    center = corners.mean(axis=0)
    if np.max(np.abs((corners-center) @ normal)) > 1e-9:
        raise ValueError('STARTUP_VISIBILITY_NONPLANAR_APERTURE')
    polygon = np.column_stack(((corners-center) @ lateral, (corners-center) @ up))
    polygon = polygon[np.argsort(np.arctan2(polygon[:, 1], polygon[:, 0]))]
    edges = np.roll(polygon, -1, axis=0)-polygon
    turns = edges[:, 0]*np.roll(edges[:, 1], -1)-edges[:, 1]*np.roll(edges[:, 0], -1)
    if not np.all(turns > 0):
        raise ValueError('STARTUP_VISIBILITY_DEGENERATE_APERTURE')
    distance = float((origin-center) @ normal)
    denominator = (origin-targets) @ normal
    parameter = np.divide(distance, denominator, out=np.zeros(len(targets)), where=denominator != 0)
    crosses = (distance > 0) & (parameter > 0) & (parameter < 1)
    entry = origin+parameter[:, None]*(targets-origin)
    uv = np.column_stack(((entry-center) @ lateral, (entry-center) @ up))
    # Subtracting a translated WORLD origin loses precision before projection.
    # Bound that arithmetic as well as the final 2-D cross product; otherwise
    # an exact edge tangent can become an accepted ray after a rigid transform.
    coordinate_scale = max(1., float(np.max(np.abs(corners))), float(np.max(np.abs(origin))))
    for vertex, edge in zip(polygon, edges):
        offset = uv-vertex
        cross = edge[0]*offset[:, 1]-edge[1]*offset[:, 0]
        # Scale only floating-point degeneracy; this is not physical clearance.
        roundoff = 32*np.finfo(float).eps * np.maximum(
            coordinate_scale*np.linalg.norm(edge)*(1+np.abs(parameter)),
            np.linalg.norm(edge)*np.linalg.norm(offset, axis=1))
        crosses &= cross > roundoff
    return crosses


def box_blocks(origin_world, targets_world, world_from_box, half_size):
    """Positive-length segment/box intersection, including origin-inside."""
    origin = origin_array(origin_world)
    targets = points_array(targets_world, name='TARGETS')
    transform = np.asarray(world_from_box, dtype=float)
    half = np.asarray(half_size, dtype=float)
    if (transform.shape != (4, 4) or not np.all(np.isfinite(transform))
            or half.shape != (3,) or not np.all(np.isfinite(half)) or np.any(half <= 0)):
        raise ValueError('STARTUP_VISIBILITY_INVALID_BOX')
    local_origin = (origin-transform[:3, 3]) @ transform[:3, :3]
    local_targets = (targets-transform[:3, 3]) @ transform[:3, :3]
    directions = local_targets-local_origin
    lower, upper = np.zeros(len(targets)), np.ones(len(targets))
    valid = np.any(directions != 0, axis=1)
    for axis in range(3):
        speed = directions[:, axis]
        parallel = speed == 0
        valid &= ~(parallel & (np.abs(local_origin[axis]) >= half[axis]))
        first = np.divide(-half[axis]-local_origin[axis], speed, out=np.zeros(len(targets)), where=~parallel)
        last = np.divide(half[axis]-local_origin[axis], speed, out=np.zeros(len(targets)), where=~parallel)
        lower = np.maximum(lower, np.where(parallel, -np.inf, np.minimum(first, last)))
        upper = np.minimum(upper, np.where(parallel, np.inf, np.maximum(first, last)))
    return valid & (lower < upper) & (upper > 0) & (lower < 1)


def mesh_blocks(origin_world, targets_world, triangles_world, *, check_budget=lambda: None):
    """Exact double-sided triangle crossings after a conservative AABB filter.

    Coplanar rays have no unique plane crossing. The final native checker is
    authoritative for collisions; this function only predicts optical occlusion.
    """
    origin = origin_array(origin_world)
    targets = points_array(targets_world, name='TARGETS')
    triangles = np.asarray(triangles_world, dtype=float)
    if (triangles.ndim != 3 or triangles.shape[1:] != (3, 3)
            or not len(triangles) or not np.all(np.isfinite(triangles))):
        raise ValueError('STARTUP_VISIBILITY_INVALID_MESH')
    low = np.nextafter(triangles.min(axis=(0, 1)), -np.inf)
    high = np.nextafter(triangles.max(axis=(0, 1)), np.inf)
    direction = targets-origin
    first, last = np.zeros(len(targets)), np.ones(len(targets))
    possible = np.ones(len(targets), dtype=bool)
    for axis in range(3):
        speed = direction[:, axis]
        parallel = speed == 0
        possible &= ~parallel | ((origin[axis] >= low[axis]) & (origin[axis] <= high[axis]))
        a = np.divide(low[axis]-origin[axis], speed, out=np.zeros(len(targets)), where=~parallel)
        b = np.divide(high[axis]-origin[axis], speed, out=np.zeros(len(targets)), where=~parallel)
        first = np.maximum(first, np.where(parallel, -np.inf, np.minimum(a, b)))
        last = np.minimum(last, np.where(parallel, np.inf, np.maximum(a, b)))
    indices = np.flatnonzero(possible & (first <= last) & (last > 0) & (first < 1))
    result = np.zeros(len(targets), dtype=bool)
    edge1, edge2 = triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0]
    origin_to_v0 = origin-triangles[:, 0]
    q = np.cross(origin_to_v0, edge1)
    numerator = np.einsum('ij,ij->i', edge2, q)
    for begin in range(0, len(indices), 16):
        check_budget()
        batch = indices[begin:begin+16]
        rays = targets[batch]-origin
        cross = np.cross(rays[:, None, :], edge2[None, :, :])
        determinant = np.einsum('tj,rtj->rt', edge1, cross)
        parallel = np.abs(determinant) <= np.finfo(float).eps * np.maximum(
            np.linalg.norm(edge1, axis=1)[None, :] * np.linalg.norm(cross, axis=2), 1e-300)
        inverse = np.divide(1., determinant, out=np.zeros_like(determinant), where=~parallel)
        u = np.einsum('tj,rtj->rt', origin_to_v0, cross)*inverse
        v = np.einsum('rj,tj->rt', rays, q)*inverse
        t = numerator[None, :]*inverse
        inside = ~parallel & (u >= 0) & (v >= 0) & (u+v <= 1) & (t > 0) & (t < 1)
        result[batch] = np.any(inside, axis=1)
    return result
