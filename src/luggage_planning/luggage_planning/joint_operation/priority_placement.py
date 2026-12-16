"""Lexicographic layout preferences on the immutable observed surface.

Coordinates are container absolute; raster heights are floor relative. These
scores are hints, never support, free-space or motion authorization. Unknown
cells remain excluded. Current-box unusable area does not predict future cargo.
"""
import math
import numpy as np
from .placement_frontier import FrontierRanking, eroded_xy_bounds
from .compact_layout import MeasuredBoundaries
from .orientations import oriented_dimensions
from luggage_description.placement_rotation import placement_rotation

FIELDS = ('upper', 'depth_cell', 'not_corner', 'gap_excess_m',
          'unusable_cells', 'fragments', 'expansion_m2', 'support_height_m')
GAP_TARGET_M = .05


def unusable_cells(free, dimensions, *, allow_swap=True):
    """Union of cells covered by any fitting horizontal current-box footprint.

    Integral images test every origin; difference images union the rectangles.
    This is a nominal 2D preference, not a 3D/arm feasibility claim.
    """
    shapes = {tuple(dimensions)}
    if allow_swap:
        shapes.add(tuple(reversed(dimensions)))
    return _unusable_cells(free, shapes)


def _unusable_cells(free, shapes):
    free = np.asarray(free, dtype=bool)
    nx, ny = free.shape
    summed = np.pad(free.astype(np.int64), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    covered = np.zeros_like(free)
    for w, d in shapes:
        if w > nx or d > ny:
            continue
        counts = summed[w:, d:] - summed[:-w, d:] - summed[w:, :-d] + summed[:-w, :-d]
        x, y = np.nonzero(counts == w*d)
        diff = np.zeros((nx+1, ny+1), dtype=np.int64)
        for xx, yy, sign in ((x, y, 1), (x+w, y, -1), (x, y+d, -1), (x+w, y+d, 1)):
            np.add.at(diff, (xx, yy), sign)
        covered |= diff.cumsum(0).cumsum(1)[:-1, :-1] > 0
    return int(np.count_nonzero(free & ~covered))


class PriorityRanking(FrontierRanking):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # One native cell, not a box-width band. Never quantize target poses.
        self.region_width = self.resolution
        self.priority_cache = {}
        self.nominal_cache = {}
        self.measured_face_cache = {}
        self.allowed_orientation_ids = ('wdh', 'dwh')

    def priority_prefix(self, placement):
        """Exact grasp-independent prefix of evaluate; never a validity gate."""
        x, _, z = placement.container_from_box.translation
        height = placement_rotation(placement.container_from_box.quaternion_xyzw).base_size(self.dimensions)[2]
        bottom = z-height/2-self.hull.floor_z
        return (abs(bottom)>1e-8,
                math.floor((self.hull.half_x-x)/self.region_width+1e-9))

    def _nominal(self, placement):
        # Scoped to this frozen ranking snapshot; exact pose, no quantization.
        pose = placement.container_from_box
        key = (pose, tuple(self.allowed_orientation_ids))
        if key in self.nominal_cache:
            return self.nominal_cache[key]
        x, y, z = pose.translation
        rotation = placement_rotation(pose.quaternion_xyzw)
        yaw = rotation.yaw
        w, d, h = rotation.base_size(self.dimensions)
        half = np.array((abs(math.cos(yaw))*w+abs(math.sin(yaw))*d,
                         abs(math.sin(yaw))*w+abs(math.cos(yaw))*d))/2
        low, high = np.array((x, y))-half, np.array((x, y))+half
        bottom = z-h/2-self.hull.floor_z
        free = (self.states != 'unknown') & (self.heights <= bottom+1e-9)
        first = np.clip(np.floor((low-self.origin)/self.resolution+1e-9).astype(int), 0, free.shape)
        stop = np.clip(np.ceil((high-self.origin)/self.resolution-1e-9).astype(int), 0, free.shape)
        free[first[0]:stop[0], first[1]:stop[1]] = False
        shapes = {tuple(math.ceil(v/self.resolution-1e-9)
                        for v in oriented_dimensions(self.dimensions, orientation)[:2])
                  for orientation in self.allowed_orientation_ids}
        loss = _unusable_cells(free, shapes)
        old = self.key(placement, 0)
        # No per-position free raster is retained. Only scalar/footprint facts
        # are shared across grasp bindings; returned arrays are read-only.
        for value in (half, low, high):
            value.setflags(write=False)
        result = yaw, half, low, high, bottom, loss, old
        self.nominal_cache[key] = result
        return result

    def evaluate(self, placement, geometry, admission):
        pose = placement.container_from_box
        cache_key = (pose, geometry.digest(), tuple(admission.margin), admission.release_gap_m,
                     tuple(self.allowed_orientation_ids))
        if cache_key in self.priority_cache:
            return self.priority_cache[cache_key]
        x, y, z = pose.translation
        q = pose.quaternion_xyzw
        rotation = placement_rotation(q)
        w, d, h = rotation.base_size(self.dimensions)
        yaw, half, low, high, bottom, loss, old = self._nominal(placement)
        if bottom not in self.measured_face_cache:
            faces = MeasuredBoundaries(self.states, self.heights, bottom,
                                       self.origin, self.resolution).faces
            faces.setflags(write=False)
            self.measured_face_cache[bottom] = faces
        faces = self.measured_face_cache[bottom]
        bounds = eroded_xy_bounds(self.surface['geometry_descriptor'], geometry, yaw, z,
                                 admission.release_gap_m, nominal_hull_margin_m=self.resolution,
                                 depth_up=rotation.depth_up)
        from luggage_packing.attachment_geometry_adapter import placement_geometry
        from luggage_packing.placement_geometry import box_corners
        bound = placement_geometry(geometry)
        centre, axes = bound.at_release((0., 0., z), q, admission.release_gap_m)
        corners = box_corners(centre, bound.conservative_dimensions_wdh, axes)
        extent_low, extent_high = corners.min(0)[:2], corners.max(0)[:2]
        rows, anchored = [], [False, False]
        for axis in (0, 1):
            for side in (-1, 1):
                edge = low[axis] if side < 0 else high[axis]
                wall = -self.hull.half_x if axis == 0 and side < 0 else self.hull.half_x if axis == 0 else -self.hull.half_y if side < 0 else self.hull.half_y
                if axis == 1 and side > 0:
                    from luggage_description.container_geometry import y_max_at_z
                    wall = y_max_at_z(self.hull,z+h/2,0.)
                choices = [(max(0., side*(wall-edge)), 'hull', wall)]
                for face_axis, normal, coord, start, end in faces:
                    overlap = min(high[1-axis], end)-max(low[1-axis], start)
                    gap = side*(coord-edge)
                    if face_axis == axis and normal == -side and overlap > 0 and gap >= -1e-9:
                        choices.append((max(0., gap), 'observed_grid_face', coord))
                gap, source, coordinate = min(choices)
                required = (max(0., -extent_low[axis]-half[axis]) if side < 0
                            else max(0., extent_high[axis]-half[axis])) + admission.margin[axis]
                if source == 'hull' and bounds is not None:
                    anchor = (max(bounds[0][axis],wall-extent_low[axis]+admission.margin[axis])
                              if side < 0 else min(bounds[1][axis],wall-extent_high[axis]-admission.margin[axis]))
                    required = max(0.,side*(wall-(anchor+side*half[axis])))
                    near = abs(pose.translation[axis]-anchor) <= self.resolution+1e-9
                else:
                    near = gap <= required+self.resolution+1e-9
                anchored[axis] |= near
                # A broad opening remains useful space, not a penalized gap.
                narrow = gap < min(w, d)
                rows.append(dict(axis=axis, side=side, source=source, coordinate=float(coordinate),
                    nominal_gap_m=float(gap), required_clearance_m=float(required), anchor=bool(near),
                    narrow=bool(narrow), geometric_limit=bool(required > GAP_TARGET_M),
                    target_met=bool(gap <= GAP_TARGET_M),
                    avoidable_excess_m=float(max(0.,gap-max(GAP_TARGET_M,required)))))
        gap_loss = max((row['avoidable_excess_m'] for row in rows if row['narrow']), default=0.)
        score = (abs(bottom)>1e-8, old[2], not all(anchored), gap_loss, loss, old[4], old[7], bottom)
        score = tuple(v.item() if isinstance(v,np.generic) else v for v in score)
        detail = dict(fields=FIELDS, values=score, faces=rows, gap_target_m=GAP_TARGET_M,
                      depth_resolution_m=self.resolution, scope='nominal_layout_preference_not_admission')
        self.priority_cache[cache_key] = score, detail
        return score, detail
