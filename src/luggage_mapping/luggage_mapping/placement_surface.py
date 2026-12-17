"""Immutable, measured-only surface diagnostics for a complete observer snapshot.

Array order is [y, x]. Z is absolute in container_link. Labels are local to the
exact source, including observation revision. Only the original volume describes
clearance. A fitted plane supplies neither contact nor new free-space evidence.
"""
from dataclasses import dataclass
import math

import numpy as np

from luggage_surface_geometry import contours, extract_grid
from .snapshot import MapSnapshot, bound_surface_record
from .source import OperationMapSource
from .surface import ConfirmedSurface


@dataclass(frozen=True)
class Contour:
    parent: int
    xy_cells: tuple[tuple[int, int], ...]


@dataclass(frozen=True, eq=False)
class PlacementPlane:
    plane_id: int
    normal: tuple[float, float, float]
    d_m: float
    cells: int
    area_m2: float
    mean_z_container_m: float
    height_counts_m: tuple[tuple[float, int], ...]
    tilt_deg: float
    rms_mm: float
    residual_p95_mm: float
    peak_to_valley_mm: float
    mask: np.ndarray
    contours: tuple[Contour, ...]


@dataclass(frozen=True, eq=False)
class PlacementSurfaceMap:
    source: OperationMapSource
    origin_xy_m: tuple[float, float]
    floor_z_container_m: float
    ceiling_z_container_m: float
    resolution_m: float
    state: np.ndarray
    confidence: np.ndarray
    surface_z_container: np.ndarray
    plane_id: np.ndarray
    residual_mm: np.ndarray
    planes: tuple[PlacementPlane, ...]


def _readonly(array):
    array.flags.writeable = False
    return array


def _admit(snapshot, expected):
    if (not isinstance(snapshot, MapSnapshot) or not isinstance(expected, OperationMapSource)
            or expected.producer != 'observer' or snapshot.source != expected
            or snapshot.volume.source != expected or not isinstance(snapshot.surface, ConfirmedSurface)
            or not snapshot.surface.surface_cdr or not snapshot.surface.confirmation_json):
        raise ValueError('PLACEMENT_SURFACE_SNAPSHOT_REQUIRED')
    volume = snapshot.volume
    return bound_surface_record(snapshot.surface, volume)


def _check_geometry(volume, expected, record):
    origin = tuple(record['origin_xy_container'])
    floor, ceiling = record['floor_z_container'], record['ceiling_z_container']
    cell = volume.resolution_m
    nx, ny, nz = volume.dimensions_xyz
    if (record['frame_id'] != 'container_link' or record['height_datum'] != 'container_origin'
            or record['length_unit'] != 'm' or record['contract_version'] != 2
            or record['epoch'] != expected.epoch
            or record['validity_generation'] != expected.validity_generation
            or record['stamp_ns'] != (expected.last_integrated_stamp_ns or expected.initialization_stamp_ns)
            or record['resolution_m'] != cell or (*origin, floor) != volume.origin_container
            or len(origin) != 2 or not all(map(math.isfinite, (*origin, cell, floor, ceiling)))
            or cell <= 0 or min(nx, ny, nz) <= 0 or math.ceil((ceiling-floor)/cell) != nz
            or len(volume.states) != nx*ny*nz or len(volume.active) != nx*ny*nz
            or len(volume.evidence_sources) != nx*ny*nz):
        raise ValueError('PLACEMENT_SURFACE_INVALID_GEOMETRY_OR_IDENTITY')


def _plane(info, floor, z, labels, residual):
    # Native equations use height above the inner floor. For absolute z,
    # z = ax + by + (c + floor). Normalize the whole equation including d.
    a, b, c = info['abc_m']
    norm = math.sqrt(1 + a*a + b*b)
    mask = labels == info['plane_id']
    paths = tuple(Contour(row['parent'], tuple(map(tuple, row['xy_cells'])))
                  for row in contours(mask))
    heights, counts = np.unique(z[mask], return_counts=True)
    return PlacementPlane(
        plane_id=info['plane_id'], normal=(-a/norm, -b/norm, 1/norm), d_m=-(c+floor)/norm,
        cells=info['cells'], area_m2=info['area_m2'], mean_z_container_m=floor+info['height_m'],
        height_counts_m=tuple(zip(heights.tolist(), counts.tolist())),
        tilt_deg=info['tilt_deg'], rms_mm=info['rms_mm'],
        residual_p95_mm=float(np.percentile(np.abs(residual[mask]), 95)),
        peak_to_valley_mm=info['peak_to_valley_mm'], mask=_readonly(mask), contours=paths)


def derive_placement_surface(snapshot: MapSnapshot, *, expected_source: OperationMapSource) -> PlacementSurfaceMap:
    """Derive planes from an already admitted native snapshot, without holding a lease.

    The caller pins the expected source and handles lifecycle/freshness via its
    snapshot port. This pure function never consults the current global map.
    """
    return _from_observer_record(snapshot, _admit(snapshot, expected_source))


def _from_observer_record(snapshot, record):
    """Internal path for a bound record, never for independent caller-supplied arrays."""
    _check_geometry(snapshot.volume, snapshot.source, record)
    nx, ny, _ = snapshot.volume.dimensions_xyz
    cell = snapshot.volume.resolution_m
    origin = tuple(record['origin_xy_container'])
    floor, ceiling = record['floor_z_container'], record['ceiling_z_container']
    # Surface wire data is x-major. Transpose exactly once at this boundary.
    state = np.asarray(record['state'], dtype=object).T
    confidence = np.asarray(record['confidence'], dtype=object).T
    z = np.asarray(record['surface_z_container'], dtype=float).T
    if any(array.shape != (ny, nx) for array in (state, confidence, z)):
        raise ValueError('PLACEMENT_SURFACE_SHAPE_MISMATCH')
    occupied, free, unknown = state == 'occupied', state == 'free', state == 'unknown'
    sensor = confidence == 'sensor'
    if (not (occupied | free | unknown).all() or np.any(unknown != (confidence == 'unknown'))
            or np.any(occupied & ~sensor)
            or np.any(free & ~(sensor | (confidence == 'verified_geometry') | (confidence == 'initial_empty')))
            or not np.isnan(z[unknown]).all() or not np.isfinite(z[~unknown]).all()
            or np.any(z[free] != floor) or np.any(z[occupied] <= floor) or np.any(z[occupied] > ceiling)):
        raise ValueError('PLACEMENT_SURFACE_INVALID_MEASUREMENT')
    heights = np.where(occupied, z-floor, np.nan)
    # A clipped last voxel is not a whole-bin measurement. Preserve its
    # observed top but exclude it from this integer-grid model.
    bins = (ceiling-floor)/cell
    if abs(bins-round(bins)) > 1e-4:
        heights[z == ceiling] = np.nan
    y, x = np.indices((ny, nx))
    maps, patches = extract_grid(heights, x, y, cell_m=cell, origin_xy_m=origin)
    labels, residual = maps['labels'], maps['residual_mm']
    planes = tuple(_plane(info, floor, z, labels, residual) for info in patches)
    return PlacementSurfaceMap(snapshot.source, origin, floor, ceiling, cell,
                               _readonly(state), _readonly(confidence), _readonly(z),
                               _readonly(labels), _readonly(residual), planes)
