"""Fixed-height geometry for read-only placement studies, in container metres."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import ConvexHull

from luggage_description.container_geometry import contains_oriented_box
from luggage_description.placement_rotation import PlacementRotation
from luggage_packing.height_envelope import build_height_envelope
from luggage_planning.place.waypoint_generator import DEFAULT_PLACE_CLEARANCE_Z, PLACE_RELEASE_GAP_M

from .contracts import Transform
from .volume import DEFAULT_CONSERVATIVE_Z_SLIT_M, _close_conservative_z_slits


def envelope_for(volume, ceiling, height):
    shape = volume.dimensions_xyz[::-1]
    states = np.frombuffer(volume.states, 'u1').reshape(shape)
    active = np.asarray(volume.active, bool).reshape(shape)
    slit = math.floor((DEFAULT_CONSERVATIVE_Z_SLIT_M + 1e-9) / volume.resolution_m)
    closed = _close_conservative_z_slits(active & (states != 1), active, slit)
    return build_height_envelope(
        source=str(volume.source), active=active, states=states, closed=closed,
        origin_xyz=volume.origin_container, resolution_m=volume.resolution_m,
        ceiling_z=ceiling, box_height_m=height)


def _axis_weights(count, extent_cells):
    """Lengths within each cell for every centred nominal footprint, in cells."""
    width = math.ceil(extent_cells)
    low = np.arange(count - width + 1)[:, None] + (width - extent_cells) / 2
    cell = np.arange(count)
    return np.clip(np.minimum(low + extent_cells, cell + 1) - np.maximum(low, cell), 0, 1)


def coverage_grid(mask, dx, dy):
    x = _axis_weights(mask.shape[1], dx)
    y = _axis_weights(mask.shape[0], dy)
    return (y @ mask @ x.T) / (dx * dy)


def hull_margin(mask, dx, dy, resolution):
    """Minimum signed edge distance of the centre, using only clipped measured cells."""
    rows = np.flatnonzero(mask.any(axis=1))
    if not rows.size:
        return None
    # Each horizontal strip contributes only its two extreme cell edges to the hull.
    h, w = mask.shape
    left = np.maximum(mask[rows].argmax(axis=1) - w / 2, -dx / 2)
    right = np.minimum(w / 2 - mask[rows, ::-1].argmax(axis=1), dx / 2)
    low = np.maximum(rows - h / 2, -dy / 2)
    high = np.minimum(rows + 1 - h / 2, dy / 2)
    points = np.vstack([np.column_stack((x, y)) for x in (left, right) for y in (low, high)])
    if np.any(np.ptp(points, axis=0) <= 0):
        return None
    margin = -float(ConvexHull(points).equations[:, 2].max()) * resolution
    return 0.0 if abs(margin) <= 1e-12 else margin


@dataclass(frozen=True)
class Window:
    x: int
    y: int
    width: int
    depth: int
    angle: int
    center: tuple
    depth_up: bool = False

    @property
    def rotation(self):
        return PlacementRotation(math.radians(self.angle), self.depth_up)

    @property
    def pose_id(self):
        return self.rotation.pose_id

    def pose(self, heading):
        if heading not in (self.angle, self.angle + 180):
            raise ValueError('STUDY_HEADING_MISMATCH')
        rotation = PlacementRotation(math.radians(heading), self.depth_up)
        return Transform(self.center, rotation.quaternion())

    @property
    def key(self):
        return f'c{self.x:03}_{self.y:03}_f{self.angle // 90}_h{int(self.depth_up)}'

    @property
    def region(self):
        return np.s_[self.y:self.y + self.depth, self.x:self.x + self.width]


def obstruction(env, region):
    """Identify the first blocking class without treating missing evidence as free."""
    if not env.active[region].all():
        return 'inactive'
    if not env.blocked[region].any():
        return None
    states = env.states[region]
    if (states == 2).any():
        return 'occupied'
    if (states == 0).any():
        return 'unknown'
    if env.closed[region].any():
        return 'closed_slit'
    return 'envelope'


def lifted_clearance(env, hull, window, dimensions, level, padding):
    """Return independent release and vertical approach failures. No robot sweep here."""
    res = env.resolution_m
    width, depth, height = dimensions
    # Padding belongs to pickup W and D. Turning +D up expands both vertical faces.
    padded = (width + 2 * padding, depth + 2 * padding, height)
    rotation = window.rotation
    dx, dy, dz = rotation.extents(padded)
    vertical_pad = rotation.base_size((padding, padding, 0.))[2]
    x, y, z = window.center
    i, j = (window.x + window.width / 2, window.y + window.depth / 2)
    x0, y0 = math.floor(i - dx / (2 * res) + 1e-9), math.floor(j - dy / (2 * res) + 1e-9)
    x1, y1 = math.ceil(i + dx / (2 * res) - 1e-9), math.ceil(j + dy / (2 * res) - 1e-9)
    nz, ny, nx = env.active.shape
    if min(x0, y0) < 0 or x1 > nx or y1 > ny:
        return 'outside_grid', 'outside_grid'
    start = level + math.floor((PLACE_RELEASE_GAP_M - vertical_pad) / res + 1e-9)
    if start < 0:
        return 'outside_grid', 'outside_grid'

    def check(lift):
        stop = level + math.ceil((dz - vertical_pad + lift) / res - 1e-9)
        if stop > nz or not contains_oriented_box(
                hull, (x, y, z + lift), rotation.base_size(padded), rotation.yaw):
            return 'outside_hull'
        return obstruction(env, np.s_[start:stop, y0:y1, x0:x1])

    release = check(PLACE_RELEASE_GAP_M)
    # Preserve the archived upright screen. Side entry is measured from release.
    approach = DEFAULT_PLACE_CLEARANCE_Z + (PLACE_RELEASE_GAP_M if window.depth_up else 0.)
    return release, release or check(approach)
