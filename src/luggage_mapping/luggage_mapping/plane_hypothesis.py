"""Single-pass geometric estimates on an immutable F02 map, in container metres."""
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import generate_binary_structure, label

from .placement_surface import PlacementSurfaceMap
from .snapshot import MapVolume
from .source import OperationMapSource


_BAND_M = .010 + 1e-12  # Include both endpoints despite subtraction roundoff.


@dataclass(frozen=True, eq=False)
class PlaneHypothesis:
    """[y,x] arrays. Masks contain additions only. Zero IDs denote exterior or band.

    z_container_m is NaN outside mask4. native_state uses volume codes there
    where an estimate exists and -1 elsewhere. No estimate establishes contact.
    """
    source: OperationMapSource
    plane_id: int
    reference_z_m: float
    peak_to_valley_mm: float
    band_mask: np.ndarray
    mask4: np.ndarray
    mask8: np.ndarray
    disagreement: np.ndarray
    hole_id: np.ndarray
    z_container_m: np.ndarray
    native_state: np.ndarray
    conflict: np.ndarray


def _component(surface, seed, reference):
    tops = surface.surface_z_container
    groups, n = label((surface.state == 'occupied') & (abs(tops-reference) <= _BAND_M))
    overlap = np.bincount(groups[seed], minlength=n+1)
    overlap[0] = 0
    if not overlap.max():
        raise ValueError('NO_MEASURED_BAND')
    # Scan x before y to break ties in physical (x,y) order.
    tied = overlap == overlap.max()
    winner = groups.T.flat[np.argmax(tied[groups.T])]
    return groups == winner


def _holes(band, eligible, limit, connectivity):
    groups, count = label(~band, generate_binary_structure(2, connectivity))
    sizes = np.bincount(groups.ravel(), minlength=count+1)
    enclosed = np.ones(count+1, bool)
    enclosed[0] = False
    enclosed[groups[[0, -1], :]] = False
    enclosed[groups[:, [0, -1]]] = False
    keep = enclosed & (sizes <= limit)
    keep[groups[~eligible]] = False
    return np.where(enclosed[groups], groups, 0), keep[groups]


def estimate_plane(surface: PlacementSurfaceMap, volume: MapVolume, plane_id: int,
                   *, max_hole_cells: int = 16) -> PlaneHypothesis:
    """Extend a measured band once. Keep enclosed IDs even for rejected holes."""
    nx, ny, nz = volume.dimensions_xyz
    cell = surface.resolution_m
    floor = surface.floor_z_container_m
    if (surface.source != volume.source or volume.resolution_m != cell
            or volume.origin_container != (*surface.origin_xy_m, floor)
            or surface.state.shape != (ny, nx) or len(volume.states) != nx*ny*nz
            or len(volume.active) != nx*ny*nz):
        raise ValueError('PLANE_VOLUME_MISMATCH')
    if type(max_hole_cells) is not int or max_hole_cells < 0:
        raise ValueError('INVALID_HOLE_LIMIT')
    plane = next((p for p in surface.planes if p.plane_id == plane_id), None)
    if plane is None or not plane.height_counts_m:
        raise ValueError('NO_MEASURED_PLANE')
    a, b, c = plane.normal
    if (not np.isfinite([a, b, c, plane.d_m]).all() or c < .9
            or not np.isclose(a*a+b*b+c*c, 1.)):
        raise ValueError('INVALID_PLANE_FIT')
    reference = min(plane.height_counts_m, key=lambda pair: (-pair[1], pair[0]))[0]
    band = _component(surface, plane.mask, reference)
    unknown = surface.state == 'unknown'
    ids, candidates = _holes(band, unknown, max_hole_cells, 1)
    y, x = np.nonzero(candidates)
    ox, oy = surface.origin_xy_m
    z = -(plane.d_m + a*(ox+(x+.5)*cell) + b*(oy+(y+.5)*cell))/c
    k = np.floor((z-floor)/cell).astype(int)
    valid = (z >= floor) & (z < surface.ceiling_z_container_m) & (k >= 0) & (k < nz)
    indices = x+nx*(y+ny*k)
    active = np.zeros_like(unknown)
    active[y[valid], x[valid]] = [volume.active[i] for i in indices[valid]]
    # An inactive cell disqualifies its entire component in each topology.
    inactive_ids = np.unique(ids[candidates & ~active])
    candidates &= ~np.isin(ids, inactive_ids)
    _, diagnostic = _holes(band, active & unknown, max_hole_cells, 2)
    accepted = candidates[y, x] & (abs(z-reference) <= _BAND_M)
    points = y[accepted], x[accepted]
    height = np.full(band.shape, np.nan)
    height[points] = z[accepted]
    state = np.full(band.shape, -1, np.int8)
    state[points] = np.frombuffer(volume.states, np.uint8)[indices[accepted]]
    primary = np.isfinite(height)
    diagnostic &= primary
    arrays = (band, primary, diagnostic, primary ^ diagnostic, ids, height, state, state == 1)
    for array in arrays:
        array.flags.writeable = False
    return PlaneHypothesis(surface.source, plane_id, reference, plane.peak_to_valley_mm, *arrays)
