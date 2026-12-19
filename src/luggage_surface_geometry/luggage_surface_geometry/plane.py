"""Orthogonal fit for metric observations without an imposed height axis."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class PlaneFit:
    normal: np.ndarray
    centre_m: np.ndarray
    d_m: float
    residual_m: np.ndarray


def fit_plane(xyz_m, *, valid=None, reference_axis=(0., 0., 1.), min_variance_m2=0.):
    """Fit n·p+d=0. Residuals follow input order, with NaN for missing samples.

    Reject points without a unique plane, including a rank-one cloud. The
    caller may also impose a minimum variance along both tangent axes.
    """
    points = np.asarray(xyz_m, dtype=float)
    axis = np.asarray(reference_axis, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('expected N × 3 XYZ in metres')
    if axis.shape != (3,) or not np.isfinite(axis).all() or not axis.any():
        raise ValueError('finite nonzero reference axis required')
    if not np.isfinite(min_variance_m2) or min_variance_m2 < 0:
        raise ValueError('invalid minimum variance')
    keep = np.isfinite(points).all(axis=1)
    if valid is not None:
        mask = np.asarray(valid)
        if mask.shape != keep.shape or mask.dtype != bool:
            raise ValueError('one boolean per point required')
        keep &= mask
    if keep.sum() < 3:
        return None
    samples = points if keep.all() else points[keep]
    centre = samples.mean(axis=0)
    centred = samples-centre
    eig, vec = np.linalg.eigh(centred.T @ centred / len(samples))
    if eig[1] < min_variance_m2 or eig[1]-eig[0] <= 16*np.finfo(float).eps*eig[2]:
        return None
    normal = vec[:, 0]
    if normal @ axis < 0:
        normal *= -1
    distances = np.full(len(points), np.nan)
    distances[keep] = centred @ normal
    return PlaneFit(normal, centre, float(-centre @ normal), distances)
