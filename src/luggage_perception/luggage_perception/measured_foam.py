"""Full-face G10 preview. All recovered pixels retain their original depth."""
from copy import copy

import numpy as np

from .dynamic_top_surface import DynamicTopConfig, _world_points
from .instance_depth_component import ComponentConfig, erode_mask, label_components_8


def _square_sums(values, radius):
    side = 2 * radius + 1
    integral = np.pad(values, ((radius + 1, radius),) * 2).cumsum(0).cumsum(1)
    return (integral[side:, side:] - integral[:-side, side:]
            - integral[side:, :-side] + integral[:-side, :-side])


def measured_top(top, depth, region, intrinsics, transform, model):
    """Recheck the optical seed band's omissions against the actual world plane.

    A slanted view can cut through a flat top at the seed's optical Z limit.
    Only unassigned measured pixels connected to the winner may rejoin it.
    Keep the original plane, box fit, raw heights and other plane assignments.
    """
    inside = erode_mask(region, ComponentConfig().erode_mask_px)
    points, rows, cols = _world_points(depth, inside, intrinsics, transform)
    if points is None:
        return top
    tolerance = DynamicTopConfig().plane_group_tol_m
    residual = points @ top.plane_basis[2] + top.plane_offset
    near = np.abs(residual) <= 2 * tolerance
    # Two 10 mm comparisons on either side of a measured point.
    radius = max(1, round(2 * model.adjacent_step_distance_m * intrinsics.fx
                          / (np.median(depth[rows, cols]) * 0.001)))
    radius = min(radius, min(depth.shape) // 2)
    r, c = rows[near], cols[near]
    if not len(r):
        return top
    # Integral images only need the bounding window of the measured pixels.
    y, x = r - r.min(), c - c.min()
    heights = np.zeros((y.max() + 1, x.max() + 1))
    heights[y, x] = residual[near]
    observed = np.zeros(heights.shape, dtype=bool)
    observed[y, x] = True
    anchors = observed & (np.abs(heights) <= tolerance)
    anchor_count = _square_sums(anchors, radius)[y, x]
    local = _square_sums(heights * anchors, radius)[y, x] / np.maximum(anchor_count, 1)
    count = _square_sums(observed, radius)[y, x]
    coherent = ((count >= model.min_valid_cell_fraction * (2 * radius + 1)**2)
                & (anchor_count >= count / 2)
                & (np.abs(residual[near] - local) <= tolerance))
    add = np.zeros(depth.shape, dtype=bool)
    add[r, c] = (np.abs(residual[near]) <= tolerance) | coherent
    add &= top.plane_labels == 0
    labels, _ = label_components_8(top.winning_patch_mask | add)
    winner = labels[np.asarray(top.winning_patch_mask, dtype=bool)]
    if not winner.size:
        return top
    patch = labels == winner[0]
    result = copy(top)
    result.winning_patch_mask = patch
    result.plane_labels = np.where(patch & add, top.winner_plane_id, top.plane_labels)
    return result


def supported_centers(domain, model, i, j):
    """Every cell touched at zero yaw, including half-cells on both edges."""
    half = np.asarray(model.footprint_half_xy_m) + model.boundary_margin_m
    radii = np.ceil(half / domain.cell_size_m - 0.5 - 1e-10).astype(int)
    valid = domain.valid_cells
    sums = np.pad(valid, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    a, b = np.maximum(i - radii[0], 0), np.minimum(i + radii[0] + 1, valid.shape[0])
    c, d = np.maximum(j - radii[1], 0), np.minimum(j + radii[1] + 1, valid.shape[1])
    return sums[b, d] - sums[a, d] - sums[b, c] + sums[a, c] == np.prod(2 * radii + 1)


def _edge_strength(jumps, length, limit):
    """Largest same-sign jump sustained for length consecutive columns.

    Each column can shift by one row so oblique seams need no angle bins.
    Each path is scored by its weakest link. A missing pair breaks the path.
    """
    peak = np.zeros(len(jumps))
    counts = np.zeros(len(jumps), dtype=int)
    for signed in (jumps, -jumps):
        paths = signed
        for column in range(1, length):
            previous = paths[:, :, :-1]
            best = previous.copy()
            np.maximum(best[:, 1:], previous[:, :-1], out=best[:, 1:])
            np.maximum(best[:, :-1], previous[:, 1:], out=best[:, :-1])
            paths = np.minimum(signed[:, :, column:], best)
        peak = np.maximum(peak, paths.max(axis=(1, 2)))
        counts += (paths > limit).sum(axis=(1, 2))
    return peak, counts


def measured_steps(heights, valid, cell, distance, limit):
    """Check raw cell medians at the configured physical separation.

    The G10 5 mm grid resolves 5 and 10 mm pairs. Require a persistent
    edge across four comparison distances (40 mm), or three (30 mm) when
    every comparison has a full 2x2 patch of observations on both sides.
    A raw single-cell groove is checked separately from the patch means.
    """
    reach = int(np.floor(distance / cell + 1e-9))
    if reach < 1 or min(heights.shape[1:]) < 4 * reach:
        raise ValueError('incompatible grid, footprint and step distance')
    peak = np.zeros(len(heights))
    violations = np.zeros(len(heights), dtype=int)
    for axis in (1, 2):
        z = np.swapaxes(heights, 1, axis)
        mask = np.swapaxes(valid, 1, axis)
        for gap in range(1, reach + 1):
            pairs = mask[:, gap:] & mask[:, :-gap]
            delta = np.where(pairs, z[:, gap:] - z[:, :-gap], 0.)
            value, count = _edge_strength(delta, 4 * reach, limit)
            peak = np.maximum(peak, value)
            violations += count
            if gap >= 2:
                rows = delta[:, 1:] + delta[:, :-1]
                both = pairs[:, 1:] & pairs[:, :-1]
                square = np.where(both[:, :, 1:] & both[:, :, :-1],
                                  (rows[:, :, 1:] + rows[:, :, :-1]) / 4, 0.)
                value, count = _edge_strength(square, 3 * reach, limit)
                peak = np.maximum(peak, value)
                violations += count
    return peak, violations
