"""Rebind a moved horizontal proposal to its actual, pinned support footprint.

Container coordinates are absolute. Native surface heights are floor-relative.
Only existing measured heights/the physical floor propose Z. The original
admission still checks hull, unknown volume, payload envelope and support.
"""
import math
import numpy as np

from luggage_description.container_geometry import normalize_descriptor
from luggage_packing.continuous_support import CONTINUOUS, NATIVE, ContinuousPlaneContact
from luggage_packing.horizontal_contact_support import HorizontalContactSupport
from luggage_description.operation_ratios import MIN_SUPPORT_RATIO, checked_ratio
from luggage_planning.placement_prior.contracts import Transform


class ProposalSupport:
    def __init__(self, surface, dimensions, *, min_support_ratio=MIN_SUPPORT_RATIO,
                 support_policy=NATIVE, support_model=None, bearing_direction=None):
        self.surface = surface
        self.dimensions = tuple(dimensions)
        self.bearing_direction = bearing_direction
        if support_policy == CONTINUOUS and type(support_model) is ContinuousPlaneContact and support_model.surface is surface:
            self.model = support_model
        elif support_policy == NATIVE and support_model is None:
            self.model = HorizontalContactSupport(surface)
        else:
            raise ValueError('SAME_SURFACE_SUPPORT_REQUIRED')
        self.floor_z_container = normalize_descriptor(surface['geometry_descriptor']).floor_z
        self.min_ratio = checked_ratio('min_support_ratio', min_support_ratio)

    def rebind(self, pose):
        x, y, z, w = pose.quaternion_xyzw
        yaw = 2 * math.atan2(z, w)
        if abs(x) > 1e-8 or abs(y) > 1e-8 or abs(math.remainder(yaw, math.pi/2)) > 1e-6:
            return None
        footprint = self.dimensions[:2][::-1] if round(yaw/(math.pi/2)) % 2 else self.dimensions[:2]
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
        result = self.model.evaluate(center, footprint, bottom, self.min_ratio)
        if result['reason']:
            return None
        if isinstance(self.model, ContinuousPlaneContact) and self.model.direction_verdict(result, yaw, self.bearing_direction):
            return None
        return Transform((*center, self.floor_z_container+bottom+self.dimensions[2]/2),
                         pose.quaternion_xyzw)
