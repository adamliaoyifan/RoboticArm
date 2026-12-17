"""Plane hypotheses from quantised OCC column tops, with no completion of missing cells."""
from dataclasses import dataclass

import numpy as np

from .regions import connected_patches, local_planarity


@dataclass(frozen=True)
class GridSettings:
    # A one-bin step in a full 9-wide window fits a slope of 1/6.
    # At width 7 its slope 3/14 exceeds tan(12 deg) and cuts shallow ramps.
    window: int = 9
    min_neighbours: int = 16
    max_local_rms_mm: float = 5.5
    max_tilt_deg: float = 12.
    min_cells: int = 100
    link_mm: float = 10.
    step_min_gain: float = .10
    step_min_cells_z: float = .8
    direction_count: int = 18


def components(z, valid, cfg, cell_m):
    groups = connected_patches(z, valid, cfg, unit_m=cell_m)
    counts = np.bincount(groups.ravel())
    for label in np.flatnonzero(counts[1:] >= cfg.min_cells) + 1:
        yield groups == label


def fit(x, y, z, mask):
    """Vertical least squares in cell units. Physical order fixes reduction and tie breaking."""
    xs, ys, zs = x[mask], y[mask], z[mask]
    order = np.lexsort((xs, ys))
    matrix = np.column_stack((xs, ys, np.ones_like(xs)))
    abc, _, rank, _ = np.linalg.lstsq(matrix[order], zs[order], rcond=None)
    if rank != 3:
        return None
    return abc


def step_partition(x, y, z, mask, plane, cfg):
    """Compare one sloped plane with two plateaus separated by a straight edge.

    Bin projections in physical XY, then evaluate every cut by prefix counts and
    sums. A reduction in squared error must justify the extra boundary.
    """
    n = int(mask.sum())
    if n < 2 * cfg.min_cells:
        return None
    xs, ys, zs = x[mask], y[mask], z[mask]
    a, b, c = plane
    errors = zs - (a*xs + b*ys + c)
    sse = np.sort(errors**2).sum()
    if sse < 1e-12:
        return None
    total = zs.sum()
    variance_sum = (zs*zs).sum() - total**2 / n
    best_gain = variance_sum - (1 - cfg.step_min_gain) * sse
    best = None
    for angle in np.arange(cfg.direction_count) * (np.pi / cfg.direction_count):
        projection = np.rint(xs*np.cos(angle) + ys*np.sin(angle)).astype(int)
        projection -= projection.min()
        left = np.bincount(projection).cumsum()
        cuts = np.flatnonzero((left >= cfg.min_cells) & (n-left >= cfg.min_cells))
        if not len(cuts):
            continue
        sums = np.bincount(projection, weights=zs).cumsum()[cuts]
        nl = left[cuts]
        nr = n - nl
        jump = sums/nl - (total-sums)/nr
        gain = jump**2 * nl * nr / n
        gain[np.abs(jump) < cfg.step_min_cells_z] = 0.
        k = gain.argmax()
        if gain[k] > best_gain:
            best_gain = gain[k]
            best = projection <= cuts[k]
    if best is None:
        return None
    side = np.zeros_like(mask)
    side[mask] = best
    return side, mask & ~side


def grow(x, y, z, seeds, cfg, *, cell_m):
    """Recover measured edges lost to the half window, with synchronous proposals."""
    labels = np.zeros(z.shape, np.int32)
    models = []
    for mask in seeds:
        plane = fit(x, y, z, mask)
        if plane is not None:
            models.append(plane)
            labels[mask] = len(models)
    if not models:
        return
    planes = np.array(models)
    # Slice both directions of every edge. Each round reads only last round's labels.
    down = np.s_[1:, :], np.s_[:-1, :]
    right = np.s_[:, 1:], np.s_[:, :-1]
    vacant = np.isfinite(z) & (labels == 0)
    for _ in range(cfg.window//2):
        claims = np.zeros_like(labels)
        for dst, src in (down, down[::-1], right, right[::-1]):
            r, c = np.nonzero(vacant[dst] & (labels[src] != 0))
            ids = labels[src][r, c]
            a, b, offset = planes[ids-1].T
            measured = z[dst][r, c]
            predicted = a*x[dst][r, c] + b*y[dst][r, c] + offset
            connected = np.abs(measured-z[src][r, c]) <= cfg.link_mm/(cell_m*1000)
            ok = connected & (np.abs(measured-predicted) <= 1.)
            current = claims[dst][r, c]
            conflict = (current != 0) & (current != ids)
            claims[dst][r[ok], c[ok]] = np.where(conflict[ok], -1, ids[ok])
        # Contested columns remain unassigned, even in later rounds.
        vacant &= claims == 0
        added = claims > 0
        if not added.any():
            break
        labels[added] = claims[added]
    for i in range(1, len(models)+1):
        yield labels == i


def extract_grid(height_m, x, y, cfg=None, *, cell_m, origin_xy_m):
    """x,y are the original physical column indices, even when the array is reindexed."""
    if not np.isfinite(cell_m) or cell_m <= 0:
        raise ValueError('positive metric cell size required')
    origin_xy_m = np.asarray(origin_xy_m, dtype=float)
    if origin_xy_m.shape != (2,) or not np.isfinite(origin_xy_m).all():
        raise ValueError('finite XY origin required')
    if cfg is None:
        cfg = GridSettings(link_mm=1000*cell_m)
    if cfg.window < 3 or cfg.window % 2 != 1 or cfg.min_cells < 3 or cfg.direction_count < 1:
        raise ValueError('invalid neighbourhood or component settings')
    x, y = np.asarray(x), np.asarray(y)
    z = np.asarray(height_m, dtype=float)/cell_m
    if z.ndim != 2 or x.shape != z.shape or y.shape != z.shape:
        raise ValueError('height and both index grids must have the same 2D shape')
    if not z.size:
        return dict(labels=np.zeros(z.shape, np.int32), residual_mm=z.copy(),
                    core=np.zeros(z.shape, bool), splits=0), []
    if any(a.dtype.kind not in 'iu' or a.min() < 0 for a in (x, y)):
        raise ValueError('expected nonnegative physical cell indices')
    x, y = x.astype(np.int64, copy=False), y.astype(np.int64, copy=False)
    valid = np.isfinite(z)
    if (np.isinf(z).any() or np.any(z[valid] < 0)
            or np.any(np.abs(z[valid] - np.rint(z[valid])) > 1e-4)):
        raise ValueError('expected whole voxel tops or NaN')
    # Integers keep window moment sums exact under rotations and reflections.
    z = np.rint(z)
    core = local_planarity(x, y, z, valid, cfg, cell_m=cell_m, unit_m=cell_m)
    pieces = []
    splits = 0
    for mask in grow(x, y, z, components(z, core, cfg, cell_m), cfg, cell_m=cell_m):
        cut = step_partition(x, y, z, mask, fit(x, y, z, mask), cfg)
        if cut is None:
            pieces.append(mask)
        else:
            splits += 1
            for side in cut:
                pieces.extend(components(z, side, cfg, cell_m))

    # Break size ties at the first physical cell, independent of the scan order.
    address = y*(int(x.max())+1) + x

    def key(mask):
        return -int(mask.sum()), int(address[mask].min())

    labels = np.zeros(z.shape, np.int32)
    residual = np.full(z.shape, np.nan)
    patches = []
    for mask in sorted(pieces, key=key):
        plane = fit(x, y, z, mask)
        if plane is None:
            continue
        a, b, c = plane
        tilt = np.degrees(np.arctan(np.hypot(a, b)))
        if tilt > cfg.max_tilt_deg:
            continue
        i = len(patches)+1
        labels[mask] = i
        delta = (z[mask] - (a*x[mask]+b*y[mask]+c)) * (cell_m*1000)
        residual[mask] = delta
        n = int(mask.sum())
        origin = origin_xy_m + cell_m/2
        intercept = c*cell_m - a*origin[0] - b*origin[1]
        patches.append(dict(plane_id=i, cells=n, area_m2=n*cell_m**2,
                            height_m=float(z[mask].mean()*cell_m), tilt_deg=float(tilt),
                            abc_m=[float(a), float(b), float(intercept)],
                            rms_mm=float(np.sqrt(np.mean(np.sort(delta**2)))),
                            peak_to_valley_mm=float(np.ptp(z[mask])*cell_m*1000)))
    return dict(labels=labels, residual_mm=residual, core=core, splits=splits), patches
