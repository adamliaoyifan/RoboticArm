#!/usr/bin/env python3
"""Dynamic instance-derived top-surface estimation (no ROS).

DYNAMIC-SUCTION ST-1 design decision A: starting from the isolated instance
depth component (see :mod:`luggage_perception.instance_depth_component`),
estimate the box top as

    component pixels -> world points -> gravity-constrained plane candidates
    -> connected top patch -> full-range rectangle.

Key properties fixed by the approved plan
(``docs/plans/dynamic_top_surface_and_suction_patch.md``):

- all gravity-consistent planes with at least ``min_plane_points_frac`` of
  the retained points and at least ``min_plane_inliers`` inliers are
  generated; the plane normal must be within ``normal_tol_deg`` of world
  +Z; the RANSAC-era 8 mm distance is a geometry grouping tolerance only;
- plane candidates are scored by instance support, connected image area,
  inlier fraction, residual and height. Height alone never selects, and a
  plane holding less than ``min_support_area_ratio`` of the best
  candidate's connected support area cannot win at all;
- the winning plane's connected inliers are projected into plane
  coordinates; PCA is a diagnostic seed only; the final rectangle comes
  from the convex hull over the full 0-90 degree rectangular symmetry
  range, so a PCA error greater than 20 degrees remains recoverable;
- aspect ratio below ``aspect_yaw_threshold`` yields ``yaw_valid=False``
  (never stabilized by scene_tf or a catalog prior);
- scene_tf / workspace / catalog values are never inputs to this module.

Plane generation is fully deterministic (z-cluster seeds + fixed-iteration
least-squares refinement; no RNG anywhere), so identical inputs produce
byte-identical outputs. The module performs no I/O and imports nothing from
ROS; the node layer looks up TF at the acquisition stamp and passes the
4x4 optical->world matrix in as plain numbers.
"""

from __future__ import division

import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Sequence

import numpy as np

from luggage_perception.depth_deprojection import deproject_selected
from luggage_perception.instance_depth_component import (
    largest_component_mask,
)
from luggage_perception.top_support_estimator import TopSurfaceEstimate

DETECT_DYNAMIC_TOP_NO_PLANE = "DETECT_DYNAMIC_TOP_NO_PLANE"
DETECT_DYNAMIC_TOP_NO_CONNECTED_PATCH = "DETECT_DYNAMIC_TOP_NO_CONNECTED_PATCH"
DETECT_DYNAMIC_TOP_COMPONENT_REJECTED = "DETECT_DYNAMIC_TOP_COMPONENT_REJECTED"
DETECT_DYNAMIC_TOP_TOO_FEW_POINTS = "DETECT_DYNAMIC_TOP_TOO_FEW_POINTS"
DETECT_DYNAMIC_TOP_INVALID_TRANSFORM = "DETECT_DYNAMIC_TOP_INVALID_TRANSFORM"

#: plane candidate diagnostics retained per estimate (bounded, evidence only)
MAX_PLANE_DIAGNOSTICS = 8


class BearingPolicy(str, Enum):
    """Prepare needs headroom for a later observation. Neither phase retains a sign."""

    EXECUTE = 'execute'
    PREPARE = 'prepare'


@dataclass
class DynamicTopConfig:
    """Plan-A thresholds; changing one requires a new plan generation."""

    # Plane candidate gates.
    normal_tol_deg: float = 8.0
    min_plane_points_frac: float = 0.15
    min_plane_inliers: int = 80
    plane_group_tol_m: float = 0.008   # grouping tolerance only
    #: LSQ refit iterations per z-cluster seed. 8 lets a seed band on a
    #: 6 deg tilted top converge onto the full plane (3 iterations left
    #: the labelled pixels short and downstream residual gates rejected
    #: every footprint).
    refit_iterations: int = 8
    #: plane candidates closer than this in angle and centroid height are
    #: the same physical surface (dedupe of z-cluster seeds). Surfaces
    #: further apart than the grouping tolerance stay distinct candidates.
    dedupe_angle_deg: float = 2.0
    dedupe_height_m: float = 0.009
    # Connected-support rule.
    min_support_area_ratio: float = 0.60
    # Yaw observability.
    aspect_yaw_threshold: float = 1.15
    # Scoring weights (height is deliberately absent: it only breaks exact
    # ties among eligible candidates, see _select_plane).
    weight_mask_support: float = 0.45
    weight_connected_area: float = 0.30
    weight_inlier_fraction: float = 0.15
    weight_residual: float = 0.10
    # Rectangle.
    hull_trim_residual_m: float = 0.006
    #: per-axis extent compensation for pixel quantization, in metres.
    extent_compensation_m: float = 0.0
    #: Signed end-direction determinacy gates (stack-margin-01 P1). The
    #: suction rectangle yaw is a rectangle symmetry angle and can never
    #: identify a wheel end on its own; the sign is retained only from a
    #: measured along-axis top-plane slope. A smaller measured tilt than
    #: the floor, or a slope direction more than the offset off the long
    #: axis, stays indeterminate and consumers must fail closed for
    #: directed stacking. These gates never gate the suction path itself.
    direction_slope_floor_rad: float = 0.005
    direction_max_axis_offset_rad: float = math.radians(30.0)
    prepare_direction_slope_floor_rad: float = 0.0055


@dataclass
class PlaneCandidate:
    """Diagnostic record for one plane candidate (bounded evidence)."""

    plane_id: int
    normal: tuple
    inliers: int
    rms_residual: float
    height: float
    connected_area: int
    mask_support: float
    inlier_fraction: float
    score: float
    eligible: bool
    rejected_reason: str = ""


@dataclass
class DynamicTopResult(TopSurfaceEstimate):
    """TopSurfaceEstimate plus dynamic-path diagnostics."""

    plane_candidates: tuple = ()
    pca_yaw: float = 0.0
    component_coverage: float = 0.0
    top_source: str = "dynamic"
    pixel_count: int = 0
    #: (H, W) uint8 per-pixel plane label, 0 = none, 1..N in candidate
    #: order (first candidate wins overlaps). Consumed by the suction
    #: patch evaluator (ST-2) so plane labelling is computed once.
    plane_labels: object = None
    #: index (1-based into plane_labels) of the winning plane.
    winner_plane_id: int = 0
    #: Exact connected winning patch, before rectangle/convex-hull fitting.
    #: Keeps holes and disconnected patches out of full-footprint admission.
    winning_patch_mask: object = None
    #: winning plane frame as ((u_axis, v_axis, normal), d): orthonormal
    #: basis in plane coords plus the plane offset (p.n + d = height).
    plane_basis: tuple = ()
    plane_offset: float = 0.0
    #: Signed long-axis end direction retained from measurement
    #: (stack-margin-01 P1.1). ``direction_yaw_rad`` is the world yaw of
    #: the measured downhill end of the long axis in (-pi, pi]; it is set
    #: only when ``direction_kind`` names a measured kind, and stays
    #: ``None``/"indeterminate" otherwise. ``direction_uncertainty_rad``
    #: is the angular half-width of that measurement. The suction
    #: rectangle ``yaw`` above stays a mod-pi symmetry angle and must
    #: never be read as an end direction.
    direction_yaw_rad: Optional[float] = None
    direction_kind: str = "indeterminate"
    direction_uncertainty_rad: Optional[float] = None
    direction_confidence: float = 0.0


def _identity_like(mat):
    mat = np.asarray(mat, dtype=np.float64)
    if mat.shape != (4, 4):
        raise ValueError("optical_to_world must be a 4x4 matrix")
    return mat


def _world_points(depth_mm, component_mask, intrinsics, mat4):
    """Component pixels -> optical points -> world points (+ pixel provenance).

    Returns ``(points_world (N,3) float64, vu (N,), uu (N,))`` or
    ``(None, None, None)`` when nothing valid remains.
    """
    mask = np.asarray(component_mask, dtype=bool)
    vu, uu = np.nonzero(mask)
    if len(vu) == 0:
        return None, None, None
    depth = np.asarray(depth_mm)
    valid = np.isfinite(depth[vu, uu]) & (depth[vu, uu] > 0)
    if not valid.all():
        uu, vu = uu[valid], vu[valid]
    if len(vu) == 0:
        return None, None, None
    cam_pts, _ = deproject_selected(depth, uu, vu, intrinsics)
    if len(cam_pts) == 0:
        return None, None, None
    hom = np.concatenate(
        (cam_pts.astype(np.float64),
         np.ones((len(cam_pts), 1), dtype=np.float64)), axis=1)
    world = (hom @ _identity_like(mat4).T)[:, :3]
    finite = np.isfinite(world).all(axis=1)
    if not finite.all():
        world, vu, uu = world[finite], vu[finite], uu[finite]
        if len(world) == 0:
            return None, None, None
    return world, vu, uu


def _fit_plane_lsq(points):
    """Least-squares plane through points -> (unit normal (+Z-ish), d).

    Returns ``(None, None)`` for degenerate input.
    """
    if len(points) < 3:
        return None, None
    centroid = points.mean(axis=0)
    centered = points - centroid
    try:
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
    except np.linalg.LinAlgError:
        return None, None
    normal = vt[-1]
    norm = float(np.linalg.norm(normal))
    if norm < 1e-12:
        return None, None
    normal = normal / norm
    if normal[2] < 0.0:
        normal = -normal
    d = -float(normal @ centroid)
    return normal, d


def _plane_candidates(points, cfg):
    """All gravity-consistent planes; deterministic z-cluster + LSQ refits.

    Seeds come from z-bins of the grouping tolerance (each needing the
    min inlier count); every seed is refined by a fixed number of
    least-squares refits with inliers re-selected inside the grouping
    tolerance. Duplicated refinements of one physical surface collapse.
    """
    n = len(points)
    min_inliers = max(int(cfg.min_plane_inliers),
                      int(math.ceil(cfg.min_plane_points_frac * n)))
    if n < 3 or min_inliers < 3:
        return []
    bw = float(cfg.plane_group_tol_m)
    z = points[:, 2]
    lo = math.floor(float(z.min()) / bw) * bw
    hi = math.ceil(float(z.max()) / bw) * bw
    n_bins = max(1, int(round((hi - lo) / bw)))
    centers = lo + bw * (np.arange(n_bins) + 0.5)
    counts = np.empty(n_bins, dtype=np.int64)
    for i, c in enumerate(centers):
        counts[i] = int((np.abs(z - c) < bw).sum())
    seeds = centers[counts >= min_inliers]

    cos_tol = math.cos(math.radians(cfg.dedupe_angle_deg))
    normal_tol = math.cos(math.radians(cfg.normal_tol_deg))
    candidates = []
    for seed in seeds:
        normal = np.array([0.0, 0.0, 1.0])
        d = -float(seed)
        inlier_idx = None
        for _ in range(max(1, int(cfg.refit_iterations))):
            dist = points @ normal + d
            inlier_idx = np.abs(dist) <= bw
            if int(inlier_idx.sum()) < min_inliers:
                break
            fitted = _fit_plane_lsq(points[inlier_idx])
            if fitted[0] is None:
                break
            normal, d = fitted
        if inlier_idx is None or int(inlier_idx.sum()) < min_inliers:
            continue
        if float(normal[2]) < normal_tol:
            continue
        # Dedupe against accepted candidates (same physical surface).
        duplicate = False
        for cand in candidates:
            if (float(cand["normal"] @ normal) >= cos_tol
                    and abs(cand["height"] - _plane_height(
                        normal, d, points[inlier_idx])) <=
                    float(cfg.dedupe_height_m)):
                if int(inlier_idx.sum()) > int(cand["inlier_idx"].sum()):
                    cand.update(
                        normal=normal, d=d, height=_plane_height(
                            normal, d, points[inlier_idx]),
                        inlier_idx=inlier_idx.copy())
                duplicate = True
                break
        if not duplicate:
            candidates.append({
                "normal": normal, "d": d,
                "height": _plane_height(normal, d, points[inlier_idx]),
                "inlier_idx": inlier_idx.copy(),
                "rms": float(np.sqrt(np.mean(
                    (points[inlier_idx] @ normal + d) ** 2))),
            })
    return candidates


def _plane_height(normal, d, points):
    """Plane world-Z at the centroid of ``points`` (on-plane height)."""
    centroid = points.mean(axis=0)
    return float(-(d + normal[0] * centroid[0]
                   + normal[1] * centroid[1]) / normal[2])


def _connected_stats(shape, inlier_pixels):
    """Largest 8-connected blob of an inlier pixel set -> (mask, area)."""
    blob_mask = np.zeros(shape, dtype=bool)
    blob_mask[inlier_pixels[0], inlier_pixels[1]] = True
    largest = largest_component_mask(blob_mask)
    return largest, int(largest.sum())


def _mask_support(blob_mask, instance_region):
    """Fraction of blob pixels inside the original instance region."""
    if instance_region is None:
        return 1.0
    region = np.asarray(instance_region, dtype=bool)
    total = int(blob_mask.sum())
    if total == 0:
        return 0.0
    return float((blob_mask & region).sum()) / float(total)


def _select_plane(candidates, blob_masks, areas, mask_supports, inlier_fracs,
                  rms_list, heights, cfg):
    """Deterministic plan-A selection.

    Eligibility: connected support area >= ``min_support_area_ratio`` times
    the best candidate's. Score: weighted mask support / connected area /
    inlier fraction / residual — height only breaks exact score ties
    (prefer the higher plane), so height alone can never select a plane.
    Returns the winning index and per-candidate diagnostics.
    """
    best_area = max(areas) if areas else 0
    eligible = [a >= float(cfg.min_support_area_ratio) * best_area
                for a in areas]
    diag = []
    for i in range(len(candidates)):
        diag.append(PlaneCandidate(
            plane_id=i,
            normal=tuple(float(v) for v in candidates[i]["normal"]),
            inliers=int(candidates[i]["inlier_idx"].sum()),
            rms_residual=float(rms_list[i]),
            height=float(heights[i]),
            connected_area=int(areas[i]),
            mask_support=float(mask_supports[i]),
            inlier_fraction=float(inlier_fracs[i]),
            score=0.0, eligible=bool(eligible[i])))
    if not any(eligible):
        return None, diag
    scores = []
    for i in range(len(candidates)):
        area_frac = areas[i] / float(best_area) if best_area else 0.0
        res_score = 1.0 - min(
            1.0, rms_list[i] / float(cfg.plane_group_tol_m))
        scores.append(
            cfg.weight_mask_support * mask_supports[i]
            + cfg.weight_connected_area * area_frac
            + cfg.weight_inlier_fraction * inlier_fracs[i]
            + cfg.weight_residual * res_score)
    for i in range(len(diag)):
        diag[i].score = float(scores[i])
    # Highest score wins; exact ties -> higher plane; then lower plane_id.
    winner = max(
        (i for i in range(len(candidates)) if eligible[i]),
        key=lambda i: (scores[i], heights[i], -i))
    for i in range(len(diag)):
        if eligible[i] and i != winner:
            diag[i].rejected_reason = "outscored"
        elif not eligible[i]:
            diag[i].rejected_reason = "support_area_below_ratio"
    return winner, diag


def _plane_basis(normal):
    """Stable in-plane orthonormal basis (u, v), u ~ world +X.

    Gram-Schmidt against the world axis least aligned with ``normal``:
    cross(z, n) degenerates as n approaches +Z (the normal case here), so
    it cannot seed the basis.
    """
    n = np.asarray(normal, dtype=np.float64)
    seed = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 \
        else np.array([0.0, 1.0, 0.0])
    u = seed - float(seed @ n) * n
    norm = float(np.linalg.norm(u))
    if norm < 1e-12:
        u = np.array([0.0, 1.0, 0.0]) - n[1] * n
        norm = float(np.linalg.norm(u))
    u = u / norm
    v = np.cross(n, u)
    return u, v


def _convex_hull(points_2d):
    """Monotone-chain hull; returns (m, 2) vertices CCW (m >= 3)."""
    pts = np.asarray(points_2d, dtype=np.float64)
    order = np.lexsort((pts[:, 1], pts[:, 0]))
    pts = pts[order]
    # Drop duplicates for a strictly monotone chain.
    keep = np.ones(len(pts), dtype=bool)
    keep[1:] = np.any(pts[1:] != pts[:-1], axis=1)
    pts = pts[keep]
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return ((a[0] - o[0]) * (b[1] - o[1])
                - (a[1] - o[1]) * (b[0] - o[0]))

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = np.array(lower[:-1] + upper[:-1], dtype=np.float64)
    return hull if len(hull) >= 3 else pts


def _min_area_rectangle(hull):
    """Rotating-calipers minimum-area rectangle over the full 0-90 deg.

    Returns ``(yaw_axis_a, extent_a, extent_b, center_uv)`` where
    ``yaw_axis_a`` is the RAW hull-edge-aligned axis angle (not reduced
    modulo 90 deg — the caller needs to know which returned extent belongs
    to which axis to pick the long side). Deterministic: first strictly
    smaller area in hull edge order wins.
    """
    if len(hull) < 3:
        if len(hull):
            return 0.0, 0.0, 0.0, (float(hull[:, 0].mean()),
                                    float(hull[:, 1].mean()))
        return 0.0, 0.0, 0.0, (0.0, 0.0)
    best = None
    m = len(hull)
    for i in range(m):
        edge = hull[(i + 1) % m] - hull[i]
        elen = float(np.linalg.norm(edge))
        if elen < 1e-12:
            continue
        axis = edge / elen
        side = np.array([-axis[1], axis[0]])
        proj_a = hull @ axis
        proj_b = hull @ side
        extent_a = float(proj_a.max() - proj_a.min())
        extent_b = float(proj_b.max() - proj_b.min())
        area = extent_a * extent_b
        if best is None or area < best[0] - 1e-15:
            center = (axis * ((proj_a.max() + proj_a.min()) * 0.5)
                      + side * ((proj_b.max() + proj_b.min()) * 0.5))
            yaw = float(math.atan2(axis[1], axis[0]))
            best = (area, yaw, extent_a, extent_b, tuple(center))
    area, yaw, extent_a, extent_b, center = best
    return yaw, extent_a, extent_b, center


def _signed_end_direction(normal, long_axis, run_m, rms_m, config, *,
                          bearing_policy=BearingPolicy.EXECUTE):
    """Measured signed long-axis end direction from the top-plane slope.

    The rectangle axis is a symmetry angle; the sign (which end) comes
    only from the fitted plane's along-axis slope: a tilted box rests or
    hangs lower end first, so the downhill direction names the measured
    end. Returns ``(yaw_rad, kind, uncertainty_rad)`` with
    ``kind="indeterminate"`` and ``yaw_rad=None`` unless the slope is
    measurable and aligned with the long axis. Uncertainty is the
    misalignment of the slope direction off the axis plus the tilt
    implied by the plane residual over the measured run.
    """
    horizontal = math.hypot(normal[0], normal[1])
    vertical = abs(float(normal[2]))
    tilt = math.atan2(horizontal, max(vertical, 1e-9))
    floor = (config.prepare_direction_slope_floor_rad if bearing_policy == BearingPolicy.PREPARE
             else config.direction_slope_floor_rad)
    if tilt < float(floor):
        return None, "indeterminate", None
    axis_x, axis_y = float(long_axis[0]), float(long_axis[1])
    axis_norm = math.hypot(axis_x, axis_y)
    if axis_norm < 1e-9:
        return None, "indeterminate", None
    axis_x, axis_y = axis_x / axis_norm, axis_y / axis_norm
    # Steepest descent on the top plane, projected to the horizontal. For
    # z = f(x, y) the fitted unit normal is proportional to
    # (-df/dx, -df/dy, 1), so its horizontal part already points toward
    # the lower (downhill) end.
    down_x, down_y = float(normal[0]), float(normal[1])
    down_norm = math.hypot(down_x, down_y)
    if down_norm < 1e-12:
        return None, "indeterminate", None
    down_x, down_y = down_x / down_norm, down_y / down_norm
    alignment = axis_x * down_x + axis_y * down_y
    misalignment = math.acos(max(-1.0, min(1.0, abs(alignment))))
    if misalignment > float(config.direction_max_axis_offset_rad):
        return None, "indeterminate", None
    # The slope is measurable over the patched run; a residual of that
    # size over the run bounds the tilt error, and the misalignment of
    # slope versus axis bounds the end choice.
    run = max(float(run_m), 1e-6)
    uncertainty = misalignment + math.atan2(max(float(rms_m), 0.0), run)
    yaw = math.atan2(axis_y, axis_x)
    if alignment < 0.:
        yaw += math.pi
    if yaw > math.pi:
        yaw -= 2. * math.pi
    if yaw <= -math.pi:
        yaw = math.pi
    return yaw, "body_slope", uncertainty


@dataclass(frozen=True)
class RobustTopPlane:
    """Upward unit normal with p.n + offset = 0, all points in container_link."""

    normal_container: np.ndarray
    offset: float
    plane_z_at_center_container: float
    inlier_mask: np.ndarray
    inlier_ratio: float
    plane_rms_m: float
    mean_var_z_m2: Optional[float]
    tilt_rad: float

    @property
    def total_rms_m(self):
        """Include the uncertainty of the per-column means."""
        return math.hypot(self.plane_rms_m, math.sqrt(self.mean_var_z_m2 or 0.))


def fit_robust_top_plane(points, *, pitch, variances=None, center_xy_container=None):
    """Fit z(x, y) to one segmented, nearly horizontal top. Return None on degeneracy.

    Seed at the median height. Recompute membership each iteration so a
    sloping plane can regain its ends. At 20 mm pitch, trim beyond 5 mm,
    use Huber weights beyond 2 mm and a 1 mm noise floor for variance
    weighting. Count and RMS always describe unweighted measured inliers.
    """
    points = np.asarray(points, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 3
            or not np.isfinite(points).all() or not math.isfinite(pitch) or pitch <= 0):
        return None
    center = (points[:, :2].mean(axis=0) if center_xy_container is None
              else np.asarray(center_xy_container, dtype=float))
    if center.shape != (2,) or not np.isfinite(center).all():
        return None
    precision = 1.
    if variances is not None:
        variances = np.asarray(variances, dtype=float)
        if (variances.shape != (len(points),) or not np.isfinite(variances).all()
                or np.any(variances < 0)):
            return None
        precision = 1. / (variances + .001**2)

    design = np.column_stack((points[:, :2] - center, np.ones(len(points))))
    z_container = points[:, 2]
    residual = np.abs(z_container - np.median(z_container))
    trim, huber = pitch / 4., pitch / 10.
    for _ in range(10):
        weights = precision * huber / np.maximum(huber, residual)
        scale = np.sqrt(np.where(residual <= trim, weights, 0.))
        try:
            coef, _, rank, _ = np.linalg.lstsq(
                design * scale[:, None], z_container * scale, rcond=None)
        except np.linalg.LinAlgError:
            return None
        if rank != 3 or not np.isfinite(coef).all():
            return None
        residual = np.abs(design @ coef - z_container)

    inliers = residual <= trim
    if inliers.sum() < 3 or np.linalg.matrix_rank(design[inliers]) != 3:
        return None
    normal = np.array([-coef[0], -coef[1], 1.])
    normal /= np.linalg.norm(normal)
    return RobustTopPlane(
        normal_container=normal,
        offset=-float(normal[:2] @ center + normal[2] * coef[2]),
        plane_z_at_center_container=float(coef[2]), inlier_mask=inliers,
        inlier_ratio=float(inliers.mean()),
        plane_rms_m=float(np.sqrt(np.mean(residual[inliers]**2))),
        mean_var_z_m2=None if variances is None else float(variances[inliers].mean()),
        tilt_rad=math.atan2(math.hypot(*normal[:2]), normal[2]))


def elevation_top_grid(layer, shape):
    """Convert the lease's x-fastest V1 columns to surface[x, y] order.

    Invalidated columns stay missing even if legacy endpoints are available.
    The mapping owner validates lease identity, age and occupancy.
    """
    def grid(key, dtype):
        values = np.asarray(layer.get(key))
        if values.shape != (math.prod(shape),) or (dtype is bool and values.dtype != bool):
            raise ValueError('ELEVATION_GRID_MISMATCH')
        return values.astype(dtype, copy=False).reshape(shape, order='F')

    if not isinstance(layer, dict):
        raise ValueError('ELEVATION_GRID_MISMATCH')
    valid = grid('support_valid', bool)
    if 'valid' in layer:
        valid = valid & grid('valid', bool)
    heights_container = np.where(valid, grid('mean_z_container', float), np.nan)
    variances = grid('var_z_m2', float) if 'var_z_m2' in layer else None
    # The lease retains scan scatter. Both support and bearing fit cell means.
    if variances is not None and 'scan_count' in layer:
        variances = variances / np.maximum(1, grid('scan_count', float))
    return heights_container, variances


def measured_top_samples(surface, confirmation):
    """Return one measured point per sensor column and aligned optional variances."""
    sensor = ((np.asarray(surface['state']) == 'occupied') &
              (np.asarray(surface['confidence']) == 'sensor'))
    if 'elevation_stats_v1' in confirmation:
        heights_container, variances = elevation_top_grid(
            confirmation['elevation_stats_v1'], sensor.shape)
        if variances is None:
            raise ValueError('ELEVATION_GRID_MISMATCH')
    else:
        variances = None
        heights_container = np.asarray(confirmation['measured_top_z_container'], dtype=float)
        if heights_container.shape != sensor.shape:
            raise ValueError('BEARING_GRID_MISMATCH')
    mask = sensor & np.isfinite(heights_container)
    xy = ((np.argwhere(mask) + .5) * surface['resolution_m']
          + surface['origin_xy_container'])
    points = np.column_stack((xy, heights_container[mask]))
    return points, None if variances is None else variances[mask]


def box_top_mask(points, center_container, rotation, dimensions, pitch, z_slack_m):
    """Only whole cells inside the nominal footprint and close to its top."""
    width, depth, height = dimensions
    local = (points - center_container) @ rotation
    inset = np.abs(rotation[:2, :2]).sum(axis=0) * pitch / 2.
    inside = (np.abs(local[:, :2]) <= np.array([width, depth])/2. - inset).all(axis=1)
    return inside & (np.abs(local[:, 2] - height/2.) <= z_slack_m)


def _consistent_descent(top, axis, along, downhill):
    """Reject a reversal along the run or conflicting ends across the width."""
    # Order the inliers uphill to downhill, independent of the nominal yaw.
    distance = along * np.sign(downhill)
    distance = (distance - distance.min()) / np.ptp(distance)
    first, last = distance < 1./3, distance > 2./3
    middle = ~(first | last)
    if not middle.any():
        return False
    heights_container = top[:, 2]
    if not (np.median(heights_container[first]) > np.median(heights_container[middle])
            > np.median(heights_container[last])):
        return False

    across = top[:, :2] @ np.array([-axis[1], axis[0]])
    left = across < (across.min() + across.max()) / 2.
    for side in (left, ~left):
        start_container = heights_container[side & first]
        end_container = heights_container[side & last]
        if (not len(start_container) or not len(end_container)
                or np.median(start_container) <= np.median(end_container)):
            return False
    return True


def _bearing_measurement(points, axis, pitch, variances, footprint_area_m2, min_support_ratio,
                         bearing_policy):
    fit = fit_robust_top_plane(points, pitch=pitch, variances=variances)
    if fit is None or fit.normal_container[2] < math.cos(math.radians(1.)):
        return None
    top = np.asarray(points, dtype=float)[fit.inlier_mask]
    if not 0 < min_support_ratio <= 1 or fit.inlier_ratio < min_support_ratio:
        return None
    if footprint_area_m2 is not None and not (
            0 < min_support_ratio * footprint_area_m2 <= len(top) * pitch**2):
        return None
    along = top[:, :2] @ axis
    run = float(np.ptp(along))
    rms = fit.total_rms_m
    if run < 2 * pitch or rms > pitch / 2:
        return None
    normal = fit.normal_container
    yaw, kind, uncertainty = _signed_end_direction(
        normal, axis, run, rms, DynamicTopConfig(), bearing_policy=bearing_policy)
    if yaw is None:
        return None

    downhill = normal[:2] @ axis / normal[2]
    if abs(downhill) * run <= rms:
        return None
    if not _consistent_descent(top, axis, along, downhill):
        return None
    return dict(yaw_rad=yaw, kind=kind, uncertainty_rad=uncertainty,
                confidence=max(0., 1. - 2. * rms / pitch))


def _edge_row_subsets(points, axis, pitch):
    """Independently remove one pitch at each measured edge in the horizontal box frame."""
    # Keep the next row when projection roundoff puts it just inside the strip.
    strip = pitch * (1. - 1e-9)
    for direction in (axis, (-axis[1], axis[0])):
        distance = points[:, :2] @ direction
        yield distance - distance.min() >= strip
        yield distance.max() - distance >= strip


def bearing_from_top_samples(points, long_axis, pitch, *, variances=None,
                             footprint_area_m2=None, min_support_ratio=.60,
                             bearing_policy=BearingPolicy.EXECUTE):
    """Measure the downhill end from this lease alone.

    Before pickup, require a stronger nominal slope and the same signed end
    after losing any one edge row. Each refit must independently qualify for
    Execute against the original footprint. Only the nominal fit is published.
    """
    policy = BearingPolicy(bearing_policy)
    axis = np.asarray(long_axis, dtype=float)
    if axis.shape not in ((2,), (3,)):
        return None
    axis = axis[:2]
    norm = np.linalg.norm(axis)
    if norm < 1e-9 or not np.isfinite(norm):
        return None
    axis = axis / norm
    nominal = _bearing_measurement(points, axis, pitch, variances, footprint_area_m2,
                                   min_support_ratio, policy)
    if nominal is None or policy is BearingPolicy.EXECUTE:
        return nominal

    points = np.asarray(points, dtype=float)
    if variances is not None:
        variances = np.asarray(variances, dtype=float)
    for keep in _edge_row_subsets(points, axis, pitch):
        perturbed = _bearing_measurement(
            points[keep], axis, pitch, None if variances is None else variances[keep],
            footprint_area_m2, min_support_ratio, BearingPolicy.EXECUTE)
        # Both yaws are the identical nominal axis with only the sign selected by the fit.
        if perturbed is None or perturbed['yaw_rad'] != nominal['yaw_rad']:
            return None
    return nominal


def signed_end_direction_from_top_plane(normal, long_axis_world, run_m,
                                        rms_m, config=None):
    """Public signed end-direction measurement for already-fitted top planes.

    Same algorithm and determinacy gates as the dynamic-top estimate's
    ``direction_*`` fields, for producers that hold a published plane
    normal and the box's world-frame long axis but not the depth image
    (for example the frozen observed-suction domain). Returns
    ``(yaw_rad, kind, uncertainty_rad)``; ``kind == "indeterminate"``
    keeps directed stacking fail closed.
    """
    return _signed_end_direction(normal, long_axis_world, run_m, rms_m,
                                 config or DynamicTopConfig())


def estimate_dynamic_top_surface(depth_mm, component_mask, intrinsics,
                                 optical_to_world, stamp=0.0, frame="world",
                                 instance_region=None, config=None,
                                 timing=None):
    """Full dynamic top estimate for one acquisition.

    Args:
        depth_mm: (H, W) millimetre aligned depth.
        component_mask: (H, W) bool from
            :func:`~luggage_perception.instance_depth_component.\
isolate_depth_component`.
        intrinsics: object with fx/fy/cx/cy of the colour grid.
        optical_to_world: 4x4 transform at the acquisition stamp (plain
            numbers; the node looked it up, this module never does TF).
        stamp/frame: acquisition identity carried on the result.
        instance_region: original (non-eroded) bbox/mask region for mask
            support scoring; None means the component region itself.
        config: :class:`DynamicTopConfig`.

    Returns: :class:`DynamicTopResult` (``reason != "ok"`` = fail-closed
    with ``top_z/yaw`` zeroed semantics preserved by the caller rejecting).
    """
    cfg = config or DynamicTopConfig()
    timing = timing if timing is not None else {}

    def _fail(reason, plane_candidates=()):
        return DynamicTopResult(
            center_xy=np.zeros(2), top_z=0.0, yaw=0.0, width=0.0,
            depth=0.0, confidence=0.0, stamp=float(stamp),
            frame=str(frame), yaw_valid=False, aspect_ratio=1.0,
            reason=str(reason),
            plane_candidates=tuple(
                d for d in plane_candidates[:MAX_PLANE_DIAGNOSTICS]))

    _t0 = time.monotonic()
    world, vu, uu = _world_points(depth_mm, component_mask, intrinsics,
                                  optical_to_world)
    if world is None or len(world) < 3:
        return _fail(DETECT_DYNAMIC_TOP_TOO_FEW_POINTS)
    n_points = len(world)

    candidates = _plane_candidates(world, cfg)
    timing["dynamic_plane_candidates"] = len(candidates)
    if not candidates:
        return _fail(DETECT_DYNAMIC_TOP_NO_PLANE)

    shape = np.asarray(component_mask).shape
    # Instance region for mask-support scoring: the original region when
    # provided, else the component itself (support 1.0).
    region = None
    if instance_region is not None:
        region_arr = np.asarray(instance_region, dtype=bool)
        if region_arr.shape == shape:
            region = region_arr
    blob_masks, areas, mask_supports, inlier_fracs, rms_list, heights = \
        [], [], [], [], [], []
    plane_labels = np.zeros(shape, dtype=np.uint8)
    for i, cand in enumerate(candidates):
        idx = cand["inlier_idx"]
        lab_view = plane_labels[vu[idx], uu[idx]]
        plane_labels[vu[idx], uu[idx]] = np.where(
            lab_view == 0, i + 1, lab_view)
        blob, area = _connected_stats(shape, (vu[idx], uu[idx]))
        if area <= 0:
            blob_masks.append(blob)
            areas.append(0)
            mask_supports.append(0.0)
            inlier_fracs.append(float(idx.sum()) / n_points)
            rms_list.append(cand["rms"])
            heights.append(cand["height"])
            continue
        blob_masks.append(blob)
        areas.append(area)
        mask_supports.append(_mask_support(blob, region))
        inlier_fracs.append(float(idx.sum()) / n_points)
        rms_list.append(cand["rms"])
        heights.append(cand["height"])

    winner, diag = _select_plane(
        candidates, blob_masks, areas, mask_supports, inlier_fracs,
        rms_list, heights, cfg)
    if winner is None:
        return _fail(DETECT_DYNAMIC_TOP_NO_CONNECTED_PATCH,
                     plane_candidates=tuple(
                         d for d in diag[:MAX_PLANE_DIAGNOSTICS]))
    cand = candidates[winner]
    blob = blob_masks[winner]
    inlier_idx = cand["inlier_idx"]
    # Restrict to the winning connected patch pixels.
    subset = np.flatnonzero(inlier_idx)
    in_blob = blob[vu[subset], uu[subset]]
    patch_idx = subset[in_blob]
    if len(patch_idx) < 3:
        return _fail(DETECT_DYNAMIC_TOP_NO_CONNECTED_PATCH,
                     plane_candidates=tuple(
                         d for d in diag[:MAX_PLANE_DIAGNOSTICS]))
    patch_world = world[patch_idx]

    # Robust trim: plane residual gate before the hull so depth flyers on
    # the plane band cannot inflate the extents.
    dist = patch_world @ cand["normal"] + cand["d"]
    keep = np.abs(dist) <= float(cfg.hull_trim_residual_m)
    if int(keep.sum()) >= 3:
        patch_world = patch_world[keep]

    u_axis, v_axis = _plane_basis(cand["normal"])
    pts_2d = np.column_stack((patch_world @ u_axis,
                              patch_world @ v_axis))
    _t1 = time.monotonic()
    pca_yaw, _, _, _ = _pca_yaw(pts_2d)
    hull = _convex_hull(pts_2d)
    yaw_in_plane, extent_a, extent_b, center_uv = _min_area_rectangle(hull)
    timing["dynamic_rectangle_ms"] = (time.monotonic() - _t1) * 1000.0

    comp = float(cfg.extent_compensation_m)
    extent_a_comp = max(0.0, extent_a + comp)
    extent_b_comp = max(0.0, extent_b + comp)
    width, depth = (
        (extent_a_comp, extent_b_comp)
        if extent_a_comp >= extent_b_comp else (extent_b_comp, extent_a_comp))
    aspect = width / max(1e-9, depth)

    # Long-axis world yaw (0-90 deg symmetry); a in-plane angle theta from
    # the u axis maps to world direction cos(t)*u + sin(t)*v.
    if extent_a_comp >= extent_b_comp:
        long_dir = (math.cos(yaw_in_plane) * u_axis
                    + math.sin(yaw_in_plane) * v_axis)
    else:
        theta = yaw_in_plane + math.pi / 2.0
        long_dir = (math.cos(theta) * u_axis
                    + math.sin(theta) * v_axis)
    axis_yaw_signed = float(math.atan2(long_dir[1], long_dir[0]))
    yaw_world = axis_yaw_signed % math.pi

    # Separate signed end direction (bearing evidence). The suction
    # rectangle above cannot identify the wheel end; only a measured
    # along-axis top-plane slope can, and it stays indeterminate when the
    # determinacy gates fail. Consumers must fail closed for directed
    # stacking while the direction is indeterminate.
    direction_yaw, direction_kind, direction_uncertainty = (
        None, "indeterminate", None)
    if aspect >= float(cfg.aspect_yaw_threshold):
        direction_yaw, direction_kind, direction_uncertainty = \
            _signed_end_direction(cand["normal"], long_dir,
                                  max(extent_a_comp, extent_b_comp),
                                  rms_list[winner], cfg)

    # A point with in-plane coords (a, b) lies at a*u + b*v - d*n
    # (u, v orthonormal in-plane, so only the normal term carries d).
    center_world = (u_axis * center_uv[0] + v_axis * center_uv[1]
                    - cand["normal"] * cand["d"])
    center_xy = center_world[:2]
    top_z = float(center_world[2])

    inlier_frac = inlier_fracs[winner]
    res_score = 1.0 - min(1.0, rms_list[winner]
                          / float(cfg.plane_group_tol_m))
    confidence = float(
        cfg.weight_mask_support * mask_supports[winner]
        + cfg.weight_inlier_fraction * inlier_frac
        + cfg.weight_residual * res_score
        + cfg.weight_connected_area * 1.0)
    timing["dynamic_total_ms"] = (time.monotonic() - _t0) * 1000.0

    return DynamicTopResult(
        center_xy=np.asarray(center_xy, dtype=np.float64),
        top_z=float(top_z), yaw=float(yaw_world),
        width=float(width), depth=float(depth),
        confidence=float(min(1.0, confidence)),
        stamp=float(stamp), frame=str(frame),
        yaw_valid=bool(aspect >= float(cfg.aspect_yaw_threshold)),
        aspect_ratio=float(aspect), reason="ok",
        plane_candidates=tuple(d for d in diag[:MAX_PLANE_DIAGNOSTICS]),
        pca_yaw=float(pca_yaw),
        pixel_count=int(blob.sum()),
        plane_labels=plane_labels,
        winner_plane_id=int(winner) + 1,
        winning_patch_mask=blob.copy(),
        plane_basis=(u_axis, v_axis, cand["normal"]),
        plane_offset=float(cand["d"]),
        direction_yaw_rad=direction_yaw,
        direction_kind=str(direction_kind),
        direction_uncertainty_rad=direction_uncertainty,
        direction_confidence=(float(min(1.0, confidence))
                              if direction_yaw is not None else 0.0))


def _pca_yaw(points_2d):
    """PCA heading (diagnostic only in the dynamic path)."""
    if len(points_2d) < 4:
        return 0.0, 0.0, 0.0, 0.0
    centered = points_2d - points_2d.mean(axis=0)
    cov = np.cov(centered, rowvar=False)
    eigvals, eigvecs = np.linalg.eigh(cov)
    order = np.argsort(eigvals)[::-1]
    principal = eigvecs[:, order[0]]
    yaw = float(math.atan2(principal[1], principal[0]))
    proj = centered @ eigvecs[:, order]
    extent_0 = float(proj[:, 0].max() - proj[:, 0].min())
    extent_1 = float(proj[:, 1].max() - proj[:, 1].min())
    lam_max = float(eigvals[order[0]])
    lam_min = float(eigvals[order[1]])
    ratio = lam_max / max(lam_min, 1e-18) if lam_max > 1e-18 else 0.0
    if not math.isfinite(ratio):
        ratio = 0.0
    return yaw, extent_0, extent_1, ratio
