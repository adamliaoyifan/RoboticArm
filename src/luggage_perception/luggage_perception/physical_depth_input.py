"""Measured sensor-frame rays prepared for a container-frame G transaction.

No rounding, hole filling, frame lookup or sensor inference. The ROS boundary
supplies the proper rigid transform at this acquisition's stamp.
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class PhysicalRangePolicy:
    minimum_m: float
    maximum_m: float

    def __post_init__(self):
        if (not math.isfinite(self.minimum_m) or not math.isfinite(self.maximum_m)
                or not 0 < self.minimum_m < self.maximum_m):
            raise ValueError('PHYSICAL_RANGE_INVALID')


def prepare_physical_depth(points, origin, rotation, modality, policy,
                           structure_terminal=None):
    """Return transformed measured endpoints, aligned labels and input counts.

    Optical depth is Z; LiDAR keeps finite nonzero XYZ, including negative-Z
    returns, matching the O owner's measured input contract. Optical depth
    bounds do not become an unrequested LiDAR range crop.
    Filtering happens in the original physical frame, before its rigid transform.
    """
    if modality not in ('rgbd', 'lidar'):
        raise ValueError('PHYSICAL_MODALITY_INVALID')
    points = np.asarray(points, dtype=float)
    origin = np.asarray(origin, dtype=float)
    rotation = np.asarray(rotation, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('PHYSICAL_POINTS_SHAPE_INVALID')
    if (origin.shape != (3,) or rotation.shape != (3, 3)
            or not np.isfinite(origin).all() or not np.isfinite(rotation).all()
            or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-8, rtol=0)
            or abs(np.linalg.det(rotation)-1.) > 1e-8):
        raise ValueError('PHYSICAL_TRANSFORM_INVALID')
    labels = None
    if structure_terminal is not None:
        labels = np.asarray(structure_terminal)
        if (modality != 'lidar' or labels.shape != (len(points),)
                or not np.isin(labels, (0, 1)).all()):
            raise ValueError('STRUCTURE_TERMINALS_INVALID')
    finite = np.isfinite(points).all(axis=1)
    if modality == 'rgbd':
        if policy is None:
            raise ValueError('OPTICAL_DEPTH_POLICY_REQUIRED')
        below = finite & (points[:, 2] < policy.minimum_m)
        above = finite & (points[:, 2] > policy.maximum_m)
        zero = np.zeros(len(points), dtype=bool)
    else:
        below = above = np.zeros(len(points), dtype=bool)
        zero = finite & ~np.any(points != 0., axis=1)
    accepted = finite & ~below & ~above & ~zero
    selected = points[accepted] @ rotation.T + origin
    selected.setflags(write=False)
    terminals = None if labels is None else tuple(int(v) for v in labels[accepted])
    return selected, terminals, dict(raw=len(points), nonfinite=int((~finite).sum()),
        below=int(below.sum()), above=int(above.sum()), zero=int(zero.sum()),
        accepted=int(accepted.sum()))
