"""Shared deck filtering and non-overlapping plane partitions for mesh builders."""
from __future__ import annotations
from typing import Any
import numpy as np

def _mask_under_deck(
    body_xyz: np.ndarray,
    floor_deck_z: float | None,
    leg_margin: float,
) -> np.ndarray:
    if floor_deck_z is None:
        return body_xyz
    z_lo = float(floor_deck_z) + leg_margin
    keep = body_xyz[:, 2] >= z_lo
    if keep.sum() < 100:
        return body_xyz
    return body_xyz[keep]

def _cluster_by_planes(
    xyz: np.ndarray,
    planes: list[dict[str, Any]],
    dist: float,
) -> list[np.ndarray]:
    if not planes or xyz.shape[0] < 200:
        return [xyz]
    remaining = np.ones(xyz.shape[0], dtype=bool)
    clusters: list[np.ndarray] = []
    for plane in planes:
        if remaining.sum() < 100:
            break
        n = np.asarray(plane["normal"], dtype=np.float64)
        n /= np.linalg.norm(n) + 1e-12
        d = float(plane["d"])
        pts = xyz[remaining]
        sd = np.abs(pts @ n + d)
        inlier = sd < dist
        if inlier.sum() < 80:
            continue
        idx = np.where(remaining)[0][inlier]
        clusters.append(xyz[idx])
        rem_idx = np.where(remaining)[0]
        remaining[rem_idx[inlier]] = False
    if remaining.sum() >= 100:
        clusters.append(xyz[remaining])
    return clusters if clusters else [xyz]
