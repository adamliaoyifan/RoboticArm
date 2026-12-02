"""Fixed-hull voxel overlap for ranking certified release poses only.

All centres, grid origins and hull bounds are container-absolute. Dimensions
are sizes. A cell crossing a fixed hull face can become occupied when a later
view samples that face. Prefer less overlap without declaring these cells
occupied, modifying admission, or treating the count as a collision probability.
The -X opening is not a wall. No sensor truth or simulator geometry is used.
"""
import numpy as np

from luggage_description.container_geometry import EPS
from luggage_packing.placement_geometry import boxes_overlap


class HullBoundaryVoxels:
    """Request-local geometry cache; no occupancy state and no map writes."""

    def __init__(self, hull, origin_container, resolution, dimensions_xyz):
        self.hull = hull
        self.resolution = float(resolution)
        z, y, x = np.indices(tuple(dimensions_xyz)[::-1])
        centres = (np.stack((x, y, z), axis=-1).reshape(-1, 3) + .5)
        centres = np.asarray(origin_container) + centres * self.resolution
        active = self._contained(centres, 0., include_opening=True)
        interior = self._contained(centres, self.resolution / 2, include_opening=False)
        self.centres = centres[active & ~interior]

    def _contained(self, centres, half, *, include_opening):
        hull = self.hull
        x, y, z = centres.T
        ymax = np.full(len(centres), hull.half_y)
        if hull.chamfer is not None:
            chamfer = hull.chamfer
            slope = (chamfer.wall_y - chamfer.floor_y) / (chamfer.wall_z - hull.floor_z)
            ymax = np.where(z-half >= chamfer.wall_z-EPS, hull.half_y,
                np.minimum(hull.half_y, chamfer.floor_y + slope*(z-half-hull.floor_z)))
        inside = ((x+half <= hull.half_x+EPS) &
                  (y-half >= -hull.half_y-EPS) & (y+half <= ymax+EPS) &
                  (z-half >= hull.floor_z-EPS) & (z+half <= hull.ceiling_z+EPS))
        if include_opening:
            inside &= x-half >= -hull.half_x-EPS
        return inside

    def overlap_count(self, centre_container, dimensions, axes_container, margin_xyz):
        """Use the same cell/OBB overlap and existing margin as volume admission."""
        return int(boxes_overlap(self.centres,
            np.full(3, self.resolution/2) + np.asarray(margin_xyz),
            np.asarray(centre_container), dimensions, axes_container).sum())
