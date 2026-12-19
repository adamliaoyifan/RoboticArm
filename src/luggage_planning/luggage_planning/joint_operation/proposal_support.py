"""Rebind a moved horizontal proposal to its actual, pinned support footprint.

Container coordinates are absolute. Native surface heights are floor-relative.
Only existing measured heights/the physical floor propose Z. The original
admission still checks hull, unknown volume, payload envelope and support.
"""
import math
import numpy as np

from luggage_description.container_geometry import normalize_descriptor
from luggage_description.placement_rotation import placement_rotation
from luggage_packing.horizontal_contact_support import HorizontalContactSupport
from luggage_packing.placement_solver import _default_params
from luggage_planning.placement_prior.contracts import Transform


class ProposalSupport:
    def __init__(self, surface, dimensions, *, min_support_ratio=None):
        self.surface = surface
        self.dimensions = tuple(dimensions)
        self.model = HorizontalContactSupport(surface)
        self.floor_z_container = normalize_descriptor(surface['geometry_descriptor']).floor_z
        self.min_ratio = (_default_params()['min_support_ratio']
                          if min_support_ratio is None else min_support_ratio)

    def rebind(self, pose):
        try:
            extents = placement_rotation(pose.quaternion_xyzw).extents(self.dimensions)
        except ValueError:
            return None
        footprint = extents[:2]
        center = pose.translation[:2]
        origin, resolution = self.model.origin_xy_container, self.model.resolution
        first = [math.floor((center[a]-footprint[a]/2-origin[a])/resolution+1e-9) for a in range(2)]
        stop = [math.ceil((center[a]+footprint[a]/2-origin[a])/resolution-1e-9) for a in range(2)]
        if any(first[a] < 0 or stop[a] > self.model.shape[a] or stop[a] <= first[a] for a in range(2)):
            return None
        heights = self.model.heights[first[0]:stop[0], first[1]:stop[1]]
        # Below this peak the solid box would penetrate a surface column.
        # Above the peak no horizontal contact exists. This is a proposal,
        # not an inference of hidden occupancy or a new support tolerance.
        bottom = max(0., float(np.max(heights)))
        if not math.isfinite(bottom):
            return None
        if self.model.evaluate(center, footprint, bottom, self.min_ratio)['reason']:
            return None
        return Transform((*center, self.floor_z_container+bottom+extents[2]/2),
                         pose.quaternion_xyzw)
