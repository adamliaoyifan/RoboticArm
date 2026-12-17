"""Session-scoped measured pickup support. No placement or ULD state enters here.

The caller supplies a settled, exact-stamp pair in station coordinates. Its
identity binds the sensor, calibration, base and pickup-station epochs. A
changed epoch requires a new measurement, as does restarting the process.
"""

from dataclasses import asdict, dataclass
from functools import cached_property
import hashlib
import json

import cv2
import numpy as np

from .top_support_estimator import SupportPlaneEstimate

# E04 preview limits apply to all measured annulus cells, including outliers.
CELL_M = 0.010
MEDIAN_LIMIT_M = 0.005
P95_LIMIT_M = 0.010


@dataclass(frozen=True)
class PickupFloorReference:
    identity: str
    stamp_ns: int
    normal_base: tuple
    offset_m: float  # normal_base dot xyz_base = offset_m
    hull_base_xy: tuple
    base_from_station: tuple
    config_digest: str

    @cached_property
    def sha256(self):
        payload = json.dumps(asdict(self), sort_keys=True, allow_nan=False)
        return hashlib.sha256(payload.encode()).hexdigest()

    def residuals_m(self, cells_base):
        return np.abs(cells_base @ self.normal_base - self.offset_m)


def _axes(points, top):
    c, s = np.cos(top.yaw), np.sin(top.yaw)
    dx = points[:, 0] - top.center_xy[0]
    dy = points[:, 1] - top.center_xy[1]
    return dx * c + dy * s, dy * c - dx * s


def pickup_floor_cells(points, top, config, base_from_station, excluded=None):
    """Upper median per measured cm cell outside the cargo and self masks."""
    points = np.asarray(points)
    u, v = _axes(points, top)
    margin = np.maximum(abs(u) - top.width / 2, abs(v) - top.depth / 2)
    gap = top.top_z - points[:, 2]
    keep = ((margin >= config.support_inner_margin)
            & (margin <= config.support_outer_margin)
            & (gap >= config.min_luggage_height)
            & (gap <= config.max_luggage_height))
    if excluded is not None:
        mask = np.asarray(excluded)
        if mask.shape != keep.shape or mask.dtype != np.bool_:
            raise ValueError("PICKUP_FLOOR_MASK_MISMATCH")
        keep &= ~mask
    station = points[keep]
    base = station @ base_from_station[:3, :3].T + base_from_station[:3, 3]
    x, y = np.floor(base[:, :2] / CELL_M).astype(np.int64).T
    keys = (x << 32) | (y & 0xffffffff)
    order = np.lexsort((base[:, 2], keys))
    _, start, count = np.unique(keys[order], return_index=True, return_counts=True)
    return base[order[start + count // 2]]


def _connected(cells):
    # Two-cell bins tolerate stride sampling while preserving actual points.
    xy = np.floor(cells[:, :2] / (2 * CELL_M)).astype(int)
    xy -= xy.min(axis=0)
    shape = xy.max(axis=0) + 1
    if max(shape) > 1024:
        raise ValueError("PICKUP_FLOOR_INVALID_EXTENT")
    image = np.zeros(shape, np.uint8)
    image[tuple(xy.T)] = 1
    _, labels = cv2.connectedComponents(image)
    component = labels[tuple(xy.T)]
    return cells[component == np.bincount(component).argmax()]


def _fit(cells, config):
    """Fit a gravity-constrained plane, then require continuous support."""
    active = cells
    for limit in (2 * config.support_ransac_dist_thresh, config.support_ransac_dist_thresh):
        center = active.mean(axis=0)
        centered = active - center
        slopes, _, rank, _ = np.linalg.lstsq(centered[:, :2], centered[:, 2], rcond=None)
        if rank < 2:
            raise ValueError("PICKUP_FLOOR_DEGENERATE")
        normal = np.array([-slopes[0], -slopes[1], 1.0])
        normal /= np.linalg.norm(normal)
        offset = float(center @ normal)
        active = cells[np.abs(cells @ normal - offset) <= limit]
        if len(active) < config.min_support_points:
            raise ValueError("PICKUP_FLOOR_INSUFFICIENT_INLIERS")
    if normal[2] < np.cos(np.deg2rad(config.normal_tolerance_deg)):
        raise ValueError("PICKUP_FLOOR_TILT")
    return normal, offset, _connected(active)


class PickupFloorSession:
    """One owner per stationary pickup session. A missing frame cannot issue support."""

    def __init__(self):
        self.reference = None
        self.fit_count = 0
        self.issue_count = 0

    def invalidate(self):
        self.reference = None

    def support(self, points, top, *, stamp_ns, identity, config, base_from_station=None,
                excluded=None):
        """Return measured support in top.frame. Omit the transform only in base."""
        transform = np.eye(4) if base_from_station is None else np.asarray(base_from_station)
        if transform.shape != (4, 4):
            self.invalidate()
            raise ValueError("PICKUP_FLOOR_INVALID_TRANSFORM")
        rotation = transform[:3, :3]
        ref = self.reference
        # An unchanged transform was validated when the reference was issued.
        same_transform = ref is not None and np.array_equal(ref.base_from_station, transform)
        if not same_transform and (not np.isfinite(transform).all()
                or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-7, rtol=0)
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
                or np.linalg.det(rotation) < 0
                or rotation[2, 2] < np.cos(np.deg2rad(config.normal_tolerance_deg))):
            self.invalidate()
            raise ValueError("PICKUP_FLOOR_INVALID_TRANSFORM")
        if not isinstance(identity, str) or not identity.strip() or stamp_ns <= 0:
            self.invalidate()
            raise ValueError("PICKUP_FLOOR_MISSING_IDENTITY")
        payload = json.dumps(vars(config), sort_keys=True, allow_nan=False)
        digest = hashlib.sha256(payload.encode()).hexdigest()
        if ref and (ref.identity != identity or ref.config_digest != digest
                    or (not same_transform and not np.allclose(
                        ref.base_from_station, transform, atol=1e-6, rtol=0))):
            self.invalidate()
            raise ValueError("PICKUP_FLOOR_IDENTITY_CHANGED")
        if (top is None or top.reason != "ok" or min(top.width, top.depth) <= 0
                or not np.isfinite([*top.center_xy, top.top_z, top.width, top.depth, top.yaw]).all()):
            raise ValueError("PICKUP_FLOOR_INVALID_TOP")
        cells = pickup_floor_cells(points, top, config, transform, excluded)
        if len(cells) < config.min_support_points:
            raise ValueError("PICKUP_FLOOR_UNOBSERVABLE")
        if ref is None:
            self.fit_count += 1
            normal, offset, inliers = _fit(cells, config)
            hull = cv2.convexHull(inliers[:, :2].astype(np.float32)).reshape(-1, 2)
            ref = PickupFloorReference(identity, int(stamp_ns), tuple(normal), offset,
                                       tuple(map(tuple, hull.tolist())), tuple(map(tuple, transform.tolist())),
                                       digest)
        distances = ref.residuals_m(cells)
        median, p95 = np.percentile(distances, [50, 95])
        if median > MEDIAN_LIMIT_M or p95 > P95_LIMIT_M:
            self.invalidate()
            raise ValueError("PICKUP_FLOOR_CONFLICT")
        if self.reference is not None:
            inliers = cells[distances <= config.support_ransac_dist_thresh]
        station = (inliers - transform[:3, 3]) @ rotation
        u, v = _axes(station, top)
        sides = sum(int(np.count_nonzero(axis > edge)) >= config.min_inliers_per_side
                    for axis, edge in ((u, top.width / 2), (-u, top.width / 2),
                                       (v, top.depth / 2), (-v, top.depth / 2)))
        if len(inliers) < config.min_support_points or sides < config.min_support_sides:
            raise ValueError("PICKUP_FLOOR_INSUFFICIENT_COVERAGE")

        # Intersect the station vertical through this acquisition's top center.
        origin = rotation[:, :2] @ top.center_xy + transform[:3, 3]
        alignment = float(rotation[:, 2] @ ref.normal_base)
        z = float((ref.offset_m - origin @ ref.normal_base) / alignment)
        center = origin + rotation[:, 2] * z
        if cv2.pointPolygonTest(np.asarray(ref.hull_base_xy, np.float32), tuple(center[:2]), False) < 0:
            raise ValueError("PICKUP_FLOOR_OUTSIDE_REGION")
        if not config.min_luggage_height <= top.top_z - z <= config.max_luggage_height:
            raise ValueError("PICKUP_FLOOR_HEIGHT_RANGE")
        if self.reference is None:
            self.reference = ref
            self.issue_count += 1
        return SupportPlaneEstimate(support_z=z, residual=float(median), normal_alignment=alignment,
                                    side_coverage=sides / 4, inlier_count=len(inliers),
                                    confidence=sides / 4, stamp=stamp_ns * 1e-9, frame=top.frame)
