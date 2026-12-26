"""Project the exact observer inputs at their acquisition times, in metres.

Frame dictionaries are the native observation wire plus offline metadata.
D555 points are deprojected using the measured image model before integration.
Moving LiDAR scans require a dated ray transform per original return.
"""
from dataclasses import asdict, dataclass
from hashlib import sha256
import math

import numpy as np

from .surface import freeze


@dataclass(frozen=True)
class ErrorBudget:
    """Absolute vertical bounds after propagation into container_link, in metres."""
    pose_m: float
    clock_m: float
    extrinsic_m: float
    depth_m: float
    common_m: float | None

    def total(self):
        values = tuple(asdict(self).values())
        if any(v is None or not math.isfinite(v) or v < 0 for v in values):
            return None
        return sum(values)


@dataclass(frozen=True)
class FixtureCalibration:
    """One controlled sensor. No field calibration or deployment defaults."""
    sensor_id: str
    model_sha256: str
    # Explicit groups of calibrated stations. A repeated exposure is not a new view.
    stations: tuple[tuple[str, tuple[float, float, float]], ...]
    errors: ErrorBudget
    bias_m: float
    max_jump_m: float

    @property
    def digest(self):
        return sha256(freeze(asdict(self))).hexdigest()


@dataclass(frozen=True)
class Hit:
    sensor_id: str
    observation_id: str
    raw_index: int
    frame_stamp_ns: int
    stamp_ns: int
    view_id: str
    origin_container: tuple
    point_container: tuple
    range_group: str
    instance_id: str
    edge: bool
    eligible: bool


def _pose(tf, stamp):
    if not tf or stamp <= 0 or tf['stamp_ns'] != stamp:
        raise ValueError('ACQUISITION_TF_REQUIRED')
    r = np.asarray(tf['rotation'], dtype=float).reshape(3, 3)
    t = np.asarray(tf['translation'], dtype=float)
    if (t.shape != (3,) or not np.isfinite(t).all() or not np.isfinite(r).all()
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-8, rtol=0)
            or np.linalg.det(r) < 0):
        raise ValueError('INVALID_TRANSFORM')
    return r, t


def project(frame, calibration):
    """Retain even returns ineligible for fitting, including short-range hazards."""
    stamp = frame['stamp_ns']
    if frame.get('clock_locked') is not True:
        raise ValueError('CLOCK_UNLOCKED')
    rotation, origin = _pose(frame.get('transform'), stamp)
    model = frame['sensor_model']
    lidar = frame.get('lidar_xyz', False)
    if model['kind'] != ('mid360s' if lidar else 'd555'):
        raise ValueError('SENSOR_MODEL_MISMATCH')
    if not lidar:
        scale = model['depth_scale_m']
        if not math.isfinite(scale) or scale <= 0 or frame.get('depth_scale_m') != scale:
            raise ValueError('DEPTH_SCALE_MISMATCH')
        if frame.get('exposure_stamp_ns') != stamp:
            raise ValueError('EXPOSURE_STAMP_MISMATCH')
    points = np.asarray(frame['points_m'], dtype=float)
    n = len(points)
    if points.shape != (n, 3) or not np.isfinite(points).all():
        raise ValueError('INVALID_POINTS')
    indices = frame['raw_indices']
    instances = frame.get('instance_ids', [''] * n)
    edges = frame.get('edges', [False] * n)
    if (len(set(indices)) != n or len(indices) != n or len(instances) != n
            or len(edges) != n or any(type(i) is not int or i < 0 for i in indices)):
        raise ValueError('INVALID_HIT_METADATA')

    # Group by the calibrated physical station, never the topic or frame ID.
    groups = {group for group, eye in calibration.stations if eye == tuple(origin)}
    view = next(iter(groups)) if len(groups) == 1 else ''
    matched = (frame['sensor_id'] == calibration.sensor_id
               and sha256(freeze(model)).hexdigest() == calibration.model_sha256)
    stamps = [stamp] * n
    origins = [tuple(origin)] * n
    endpoints = points @ rotation.T + origin
    if lidar:
        stamps = frame.get('point_stamps_ns', ())
        transforms = frame.get('point_transforms', ())
        if len(stamps) != n or len(transforms) != n:
            raise ValueError('POINT_TF_REQUIRED')
        # The O transport receives points deskewed to its reference pose.
        # Independently reproject the raw returns at their measured poses.
        raw = np.asarray(frame.get('raw_lidar_m', points), dtype=float)
        if raw.shape != points.shape or not np.isfinite(raw).all():
            raise ValueError('INVALID_LIDAR_RETURNS')
        for i, tf in enumerate(transforms):
            r, t = _pose(tf, stamps[i])
            origins[i] = tuple(t)
            endpoint = r @ raw[i] + t
            if not np.allclose(endpoint, endpoints[i], atol=1e-8, rtol=0):
                raise ValueError('DESKEW_MISMATCH')
        points = raw
    for i, point in enumerate(points):
        if lidar:
            group = 'slant' if np.linalg.norm(point) >= .60 else 'near_lidar'
        elif .52 <= point[2] <= 3.:
            group = 'optical'
        else:
            # The 0.30–0.52 m side channel cannot qualify contact.
            group = 'near_depth' if .30 <= point[2] < .52 else 'outside_depth'
        eligible = matched and bool(view) and group in ('slant', 'optical')
        yield Hit(frame['sensor_id'], frame['observation_id'], indices[i], stamp,
                  stamps[i], view, origins[i], tuple(endpoints[i]), group,
                  instances[i], edges[i], eligible)
