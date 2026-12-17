"""Offline plane and edge experiments. No detector or suction state is updated."""

import numpy as np

from luggage_perception.dynamic_top_surface import (
    DynamicTopConfig,
    _fit_plane_lsq,
)

CALIBRATION_DEPTHS_M = (0.6, 0.8, 1.0, 1.2, 1.4)


def calibration_weights(residuals_mm):
    """Return inverse variances for five ordered ranges, 100 frames per range.

    Each frame contains one or more finite depth residuals from an independent
    reference plate. The variance floor is 1 mm².
    """
    samples = np.asarray(residuals_mm, dtype=np.float64)
    if (samples.shape[:2] != (len(CALIBRATION_DEPTHS_M), 100)
            or not samples.size or not np.isfinite(samples).all()):
        raise ValueError("expected finite residuals for five ranges × 100 frames")
    variance = samples.reshape(len(CALIBRATION_DEPTHS_M), -1).var(axis=1)
    return 1.0 / np.maximum(variance, 1.0)


def fit_depth_weighted(points, depths_m, weights=None):
    """Fit N world XYZ inliers using their N optical depths in metres.

    Interpolate inverse variances. Use the unweighted fit for the entire patch
    if any depth is outside calibration or the plane direction is ambiguous.
    """
    points = np.asarray(points, dtype=np.float64)
    depths = np.asarray(depths_m, dtype=np.float64)
    if depths.shape != (len(points),):
        raise ValueError("each inlier needs one optical depth")
    if weights is None or len(points) < 3:
        return _fit_plane_lsq(points)
    weights = np.asarray(weights, dtype=np.float64)
    if (weights.shape != (len(CALIBRATION_DEPTHS_M),)
            or not np.isfinite(weights).all() or np.any(weights <= 0)):
        raise ValueError("expected five positive finite calibration weights")
    w = np.interp(depths, CALIBRATION_DEPTHS_M, weights, left=np.nan, right=np.nan)
    if not np.isfinite(w).all() or np.ptp(w) == 0:
        return _fit_plane_lsq(points)

    center = np.average(points, axis=0, weights=w)
    centered = points - center
    scatter = centered.T @ (centered * w[:, None])
    if not np.isfinite(scatter).all():
        return None, None
    try:
        values, vectors = np.linalg.eigh(scatter)
    except np.linalg.LinAlgError:
        return _fit_plane_lsq(points)
    if values[2] <= 0 or values[1] - values[0] <= values[2] * 1e-10:
        return _fit_plane_lsq(points)
    normal = vectors[:, 0]
    if normal[2] < 0:
        normal = -normal
    return normal, -float(normal @ center)


def _huber_edge_offset(projections):
    """Fit a line at fixed orientation by reweighting its signed distances."""
    offset = np.median(projections)
    # Convert median absolute deviation to a Gaussian standard deviation.
    sigma = 1.4826 * np.median(np.abs(projections - offset))
    cutoff = max(0.001, 1.5 * sigma)
    residuals = np.abs(projections - offset)
    weights = cutoff / np.maximum(cutoff, residuals)
    return np.average(projections, weights=weights)


def refine_visible_edges(boundary_uv, rectangle, config=None):
    """Refine four offsets from visible exterior contour samples (N × 2 metres).

    Input and output follow _min_area_rectangle. Keep the same axes, long
    side and yaw validity. Never use the rectangle to infer visible support.
    """
    cfg = config or DynamicTopConfig()
    yaw, width, height, center = rectangle
    points = np.asarray(boundary_uv, dtype=np.float64)
    if (points.ndim != 2 or points.shape[1] != 2 or min(width, height) <= 0
            or len(points) < 40 or not np.isfinite(points).all()):
        return rectangle
    points = np.unique(points, axis=0)
    c, s = np.cos(yaw), np.sin(yaw)
    axes = np.array([[c, -s], [s, c]])
    local = (points - center) @ axes
    half = np.array([width, height]) / 2
    lower, upper = -half, half
    # Reassign corner samples after the first pass corrects inflated sides.
    for _ in range(2):
        distances = np.column_stack((local - lower, local - upper))
        nearest = np.argmin(np.abs(distances), axis=1)
        if np.min(np.bincount(nearest, minlength=4)) < 10:
            return rectangle
        lower, upper = np.array([
            _huber_edge_offset(local[nearest == edge, edge % 2])
            for edge in range(4)
        ]).reshape(2, 2)
    refined = upper - lower
    if np.min(refined) <= 0 or (refined[0] >= refined[1]) != (width >= height):
        return rectangle

    def yaw_valid(sides):
        compensated = np.maximum(0, sides + cfg.extent_compensation_m)
        return max(compensated) / max(1e-9, min(compensated)) >= cfg.aspect_yaw_threshold

    if yaw_valid(refined) != yaw_valid(2 * half):
        return rectangle
    shifted = center + axes @ ((upper + lower) / 2)
    return yaw, float(refined[0]), float(refined[1]), tuple(shifted)
