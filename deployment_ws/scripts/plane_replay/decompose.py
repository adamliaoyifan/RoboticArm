"""Measured-only sliding windows, connected planar regions and contour extraction."""
from dataclasses import dataclass
from luggage_surface_geometry import connected_patches, contours, fit_plane, local_planarity
import numpy as np

from recording import STEP

@dataclass(frozen=True)
class Settings:
    min_cells: int = 100
    max_tilt_deg: float = 12
    max_local_rms_mm: float = 4.5
    max_spread_mm: float = 11.
    rival_limit: float = .4
    link_mm: float = 6.
    window: int = 5
    min_neighbours: int = 8


def extract(stats, cfg=Settings()):
    x, y, z, spread, count, total, rival, last = stats
    good = (np.isfinite(z) & (spread <= cfg.max_spread_mm) &
            (rival < cfg.rival_limit) & (count >= 3))
    local = local_planarity(x, y, z, good, cfg, cell_m=STEP)
    regions = connected_patches(z, local, cfg)
    sizes = np.bincount(regions.ravel())
    ids = sorted(np.flatnonzero(sizes[1:] >= cfg.min_cells)+1, key=lambda i: -sizes[i])
    residual = np.full(z.shape, np.nan)
    labels = np.zeros(z.shape, np.int32)
    patches = []
    for i in ids:
        mask = regions == i
        xyz = np.column_stack((x[mask], y[mask], z[mask]))
        plane = fit_plane(xyz, min_variance_m2=STEP**2)
        if plane is None:
            continue
        centre, normal = plane.centre_m, plane.normal
        tilt = float(np.degrees(np.arccos(np.clip(normal[2], 0., 1.))))
        if tilt > cfg.max_tilt_deg:
            continue
        delta = plane.residual_m / normal[2]*1000.
        label = len(patches)+1
        labels[mask] = label
        residual[mask] = delta
        patches.append(dict(plane_id=label, cells=len(xyz), area_m2=len(xyz)*STEP**2,
                            centroid_m=centre.tolist(), height_m=float(centre[2]),
                            normal=normal.tolist(), d_m=plane.d_m,
                            tilt_deg=tilt, rms_mm=float(np.sqrt(np.mean(delta**2))),
                            peak_to_valley_mm=float(np.ptp(xyz[:,2])*1000),
                            residual_range_mm=float(np.ptp(delta)),
                            median_spread_mm=float(np.median(spread[mask])),
                            median_returns=float(np.median(count[mask])),
                            contours=contours(mask)))
    maps = dict(height_m=z, x_m=x, y_m=y, labels=labels, residual_mm=residual, sigma_mm=spread,
                count=count.astype('i'), total_count=total.astype('i'), rival_ratio=rival,
                last_update=last.astype('i'), local_planar=local)
    return maps, patches
