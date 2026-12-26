"""Offline entry proposals on one immutable OCC snapshot. No contact authority.

Positions and bounds are in container_link metres. Arrays are [y,x]. An index
into S1 is meaningful only against the original HeightEvidence of this call.
"""
from collections import defaultdict
from dataclasses import dataclass
import math
from types import MappingProxyType
from typing import Mapping

import numpy as np

from luggage_mapping.height_evidence import HeightEvidence
from luggage_mapping.placement_surface import _check_geometry
from luggage_mapping.snapshot import MapSnapshot, bound_surface_record
from luggage_mapping.source import OperationMapSource


XY = tuple[int, int]
EPS_M = 1e-9


@dataclass(frozen=True)
class LayerProposal:
    layer_id: int
    instance_id: str
    cells_xy: tuple[XY, ...]
    boundary_xy: tuple[XY, ...]
    s1_indices: tuple[int, ...]  # same order as cells_xy, empty for OCC only
    center_container: tuple[float, float, float]
    normal: tuple[float, float, float]
    residual_m: tuple[float, ...]  # observed minus fitted Z, in cells_xy order
    bottom_z_range_container: tuple[float, float]
    min_views: int
    reasons: tuple[str, ...]


@dataclass(frozen=True, eq=False)
class LayerIndex:
    source: OperationMapSource
    calibration_digest: str | None
    origin_xy_container: tuple[float, float]
    resolution_m: float
    layers: tuple[LayerProposal, ...]
    by_xy: Mapping[XY, tuple[int, ...]]
    native_top_z_container: np.ndarray
    raw_high_z_container: np.ndarray
    unresolved: np.ndarray
    conflict: np.ndarray


@dataclass(frozen=True, eq=False)
class EntryWindow:
    origin_xy_cell: XY
    layer_ids: tuple[int, ...]
    masks: Mapping[int, np.ndarray]  # bandwidth in mm, local [y,x]
    areas_m2: Mapping[int, float]
    unknown: np.ndarray
    above_bottom: np.ndarray
    unresolved: np.ndarray


def entry_window(index: LayerIndex, *, center_xy_container, footprint, bottom_z_container):
    """Clip a fixed horizontal footprint against raw OCC. Areas only nominate."""
    pitch = index.resolution_m
    center = np.asarray(center_xy_container, dtype=float)
    width = np.asarray(footprint, dtype=float)
    if (center.shape != (2,) or width.shape != (2,) or np.any(width <= 0)
            or not np.isfinite([*width, *center_xy_container, bottom_z_container]).all()):
        raise ValueError('INVALID_FOOTPRINT')
    start = center - width/2 - index.origin_xy_container
    end = start + width
    if (np.any(start < -EPS_M)
            or np.any(end > np.array(index.native_top_z_container.shape[::-1])*pitch + EPS_M)):
        raise ValueError('FOOTPRINT_OUTSIDE_GRID')
    x, y = np.floor((start + EPS_M)/pitch).astype(int)
    x1, y1 = np.ceil((end - EPS_M)/pitch).astype(int)
    top = index.native_top_z_container[y:y1, x:x1]
    raw = index.raw_high_z_container[y:y1, x:x1]
    dx, dy = [np.minimum(b, (i+1)*pitch) - np.maximum(a, i*pitch)
              for a, b, i in zip(start, end, (np.arange(x, x1), np.arange(y, y1)))]
    overlaps = np.outer(dy, dx)
    above = raw > bottom_z_container + EPS_M
    masks = {mm: mask & ~above for mm, mask in one_sided_bands(top, bottom_z_container).items()}
    areas = {mm: float(overlaps[mask].sum()) for mm, mask in masks.items()}
    ids = {i for j in range(y, y1) for k in range(x, x1) for i in index.by_xy.get((k, j), ())}
    return EntryWindow((int(x), int(y)), tuple(sorted(ids)), masks, areas,
                       np.isnan(top), above, index.unresolved[y:y1, x:x1])


def one_sided_bands(top_z_container, bottom_z_container):
    """Nominate observed cells under a horizontal bottom. Never admit penetration."""
    gap = bottom_z_container - top_z_container
    return {mm: (gap >= -EPS_M) & (gap <= mm / 1000 + EPS_M)
            for mm in (0, 10, 20, 30, 40)}


def native_tops(snapshot: MapSnapshot):
    """Keep the highest occupied voxel, including isolated or unverified highs."""
    v = snapshot.volume
    if snapshot.source != v.source:
        raise ValueError('MAP_SOURCE_MISMATCH')
    record = bound_surface_record(snapshot.surface, v)
    _check_geometry(v, v.source, record)
    occupied = np.frombuffer(v.states, np.uint8).reshape(v.dimensions_xyz[::-1]) == 2
    levels = len(occupied) - occupied[::-1].argmax(axis=0)
    top = v.origin_container[2] + v.resolution_m * levels
    return np.where(occupied.any(axis=0), np.minimum(top, record['ceiling_z_container']), np.nan)


@dataclass(frozen=True)
class _Sample:
    xy: XY
    z: float
    low: float
    high: float
    instance_id: str
    s1_index: int | None
    views: int
    reasons: tuple[str, ...]


def _samples(top, raw_high, conflict, heights, pitch):
    """Retain all S1 return bands and fall back to native tops elsewhere."""
    cells = defaultdict(list)
    for i, layer in enumerate(heights.layers if heights else ()):
        x, y = layer.x, layer.y
        if not (0 <= y < top.shape[0] and 0 <= x < top.shape[1]):
            raise ValueError('S1_CELL_OUTSIDE_GRID')
        raw_high[y, x] = np.fmax(raw_high[y, x], layer.raw_high_z_container)
        z = layer.z_container
        low, high = layer.low_z_container, layer.high_z_container
        reasons = set(layer.reasons)
        if low is None or high is None:
            low = high = z
            reasons.add('MISSING_HEIGHT_BOUND')
        if not all(map(math.isfinite, (low, z, high, layer.raw_high_z_container))) or not low <= z <= high:
            raise ValueError('INVALID_HEIGHT_INTERVAL')
        if not layer.instance_id:
            reasons.add('UNKNOWN_INSTANCE')
        if not layer.qualified:
            reasons.add('UNQUALIFIED_HEIGHT')
        if (not np.isfinite(top[y, x]) or z > top[y, x] + EPS_M
                or z < top[y, x] - pitch - EPS_M):
            reasons.add('NATIVE_TOP_DISAGREEMENT')
        conflict[y, x] |= bool(cells[x, y] or layer.latest_conflict or reasons.intersection(
            ('INSTANCE_EDGE', 'NATIVE_TOP_DISAGREEMENT', 'MULTIPLE_HEIGHTS')))
        cells[x, y].append(_Sample((x, y), z, low, high, layer.instance_id, i,
                                   layer.views, tuple(sorted(reasons))))
    for y, x in zip(*np.nonzero(np.isfinite(top))):
        xy = int(x), int(y)
        if xy not in cells:
            z = float(top[y, x])
            cells[xy].append(_Sample(xy, z, z - pitch, z, '', None, 0, ('OCC_ONLY',)))
    return cells


def _neighbors(xy):
    x, y = xy
    return (x-1, y), (x+1, y), (x, y-1), (x, y+1)


def _components(cells, pitch, thickness):
    pending = {}
    for (x, y), samples in cells.items():
        # One disputed estimate may contribute to a provisional fit. Multiple
        # returns at one XY, instance edges and holes remain hard boundaries.
        if len(samples) > 1 or {'MULTIPLE_HEIGHTS', 'INSTANCE_EDGE'}.intersection(samples[0].reasons):
            for sample in samples:
                yield [sample]
        else:
            pending[x, y] = samples[0]
    while pending:
        _, first = pending.popitem()
        patch = [first]
        native = first.s1_index is None
        # OCC tops are upper voxel faces. Adjacent bins can share a physical
        # endpoint, but a chain of bins is not a single quantization interval.
        span = pitch if native else math.inf
        if first.instance_id in thickness:
            span = min(span, thickness[first.instance_id] / 2)
        low = high = first.z
        for cell in patch:
            for xy in _neighbors(cell.xy):
                other = pending.get(xy)
                if (other is None or other.instance_id != first.instance_id
                        or (other.s1_index is None) != native):
                    continue
                a, b = min(low, other.z), max(high, other.z)
                # On observed surfaces allow sub-voxel slope, but split steps
                # above half a cell where the measured intervals are disjoint.
                jump = abs(cell.z - other.z)
                disjoint = max(cell.low, other.low) > min(cell.high, other.high) + EPS_M
                if (b-a > span + EPS_M or jump > pitch + EPS_M
                        or (jump > pitch/2 + EPS_M and disjoint)):
                    continue
                patch.append(pending.pop(xy))
                low, high = a, b
        yield patch


def _fit(xy, z):
    """Huber reweighting on vertical residuals about the patch centroid."""
    center = xy.mean(axis=0)
    design = np.column_stack((xy - center, np.ones(len(z))))
    coefficients = (0., 0., float(np.median(z)))
    residual = z - coefficients[2]
    if len(z) < 3 or np.ptp(z) <= EPS_M:
        return (*center, coefficients[2]), (0., 0., 1.), residual
    # Normal-consistent MAD and the conventional 95%-efficiency Huber cutoff.
    # Bound the work per connected patch, including degenerate noisy edges.
    for _ in range(6):
        scale = max(EPS_M, 1.4826 * np.median(abs(residual - np.median(residual))))
        weights = np.sqrt(np.minimum(1., 1.345 * scale / np.maximum(abs(residual), EPS_M)))
        fit, _, rank, _ = np.linalg.lstsq(design * weights[:, None], z * weights, rcond=None)
        if rank < 3:
            break
        change = np.max(abs(fit - coefficients))
        coefficients = fit
        residual = z - design @ fit
        if change < EPS_M:
            break
    normal = np.array([-coefficients[0], -coefficients[1], 1.])
    return (*center, coefficients[2]), tuple(normal / np.linalg.norm(normal)), residual


def propose_layers(snapshot: MapSnapshot, heights: HeightEvidence | None = None, *,
                   lower_thickness_m: Mapping[str, float] | None = None) -> LayerIndex:
    """Propose connected surfaces. Lower-body thickness can only split a patch."""
    thickness = lower_thickness_m or {}
    if any(not key or not math.isfinite(t) or t <= 0 for key, t in thickness.items()):
        raise ValueError('INVALID_LOWER_THICKNESS')
    if heights is not None and heights.source != snapshot.source:
        raise ValueError('S1_SOURCE_MISMATCH')
    top = native_tops(snapshot)
    raw_high = top.copy()
    conflict = np.zeros_like(top, bool)
    unresolved = np.ones_like(top, bool)
    pitch = snapshot.volume.resolution_m
    origin = snapshot.volume.origin_container[:2]
    cells = _samples(top, raw_high, conflict, heights, pitch)
    layers = []
    by_xy = defaultdict(list)
    for patch in _components(cells, pitch, thickness):
        coordinates = tuple(s.xy for s in patch)
        members = set(coordinates)
        edge = tuple(p for p in coordinates if any(q not in members for q in _neighbors(p)))
        positions = origin + (np.asarray(coordinates) + .5) * pitch
        z = np.array([s.z for s in patch])
        center, normal, residual = _fit(positions, z)
        reasons = {reason for s in patch for reason in s.reasons}
        if any(conflict[y, x] for x, y in coordinates):
            reasons.add('COLUMN_CONFLICT')
        if len(patch) < 3:
            reasons.add('INSUFFICIENT_AREA')
        if np.ptp(z) > EPS_M:
            reasons.add('NONUNIFORM_HEIGHT')
        # A horizontal bottom must consider the highest point, even if the
        # robust plane downweights that return. Missing area contributes nothing.
        bounds = max(s.low for s in patch), max(s.high for s in patch)
        layer_id = len(layers)
        layers.append(LayerProposal(layer_id, patch[0].instance_id, coordinates, edge,
            tuple(s.s1_index for s in patch if s.s1_index is not None), center, normal,
            tuple(residual), bounds, min(s.views for s in patch), tuple(sorted(reasons))))
        for x, y in coordinates:
            by_xy[x, y].append(layer_id)
            unresolved[y, x] = bool(reasons)
    for array in (top, raw_high, conflict, unresolved):
        array.flags.writeable = False
    return LayerIndex(snapshot.source, heights.calibration_digest if heights else None,
                      origin, pitch, tuple(layers), MappingProxyType({p: tuple(v) for p, v in by_xy.items()}),
                      top, raw_high, unresolved, conflict)
