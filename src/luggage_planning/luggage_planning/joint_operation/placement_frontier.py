"""Measured packing proposals, never motion permission or grasp pruning.

Settled poses and hull bounds are container absolute; adapted surface heights
are floor-relative. Size fields are dimensions. Hull erosion
uses the actual frozen attachment at release; every new target goes through the
existing bound admission. Old finite-domain targets survive every geometry.
"""
from dataclasses import dataclass
import hashlib
import math

import numpy as np

from luggage_description.container_geometry import normalize_descriptor, y_max_at_z
from luggage_packing.attachment_geometry_adapter import placement_geometry
from luggage_packing.placement_geometry import box_corners, rotation
from luggage_packing.surface_grid import surface_origin_xy_container
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform
from luggage_planning.placement_prior.requests import _placement_surface


@dataclass(frozen=True)
class FrontierResult:
    placements: tuple
    new_placements: tuple
    proposed_count: int
    rejected_count: int
    region_width_m: float
    search_incomplete: bool


def _surface(value):
    surface = value if isinstance(value, dict) else _placement_surface(value)[0]
    # No scene default, nominal cuboid or historical hull may fill missing input.
    descriptor = surface.get('geometry_descriptor')
    if not descriptor or not {'floor_z', 'ceiling_z', 'length', 'width'} <= descriptor.keys():
        raise ValueError('OBSERVED_HULL_REQUIRED')
    return surface, normalize_descriptor(descriptor)


def is_floor_placement(placement, measured_dimensions, surface):
    surface, hull = _surface(surface)
    bottom = placement.container_from_box.translation[2]-measured_dimensions[2]/2
    return abs(bottom-hull.floor_z) <= 1e-8


def common_region_width(measured_dimensions):
    """Maximum horizontal projection across both measured quarter-turn sizes."""
    dimensions = tuple(map(float, measured_dimensions))
    if len(dimensions) != 3 or min(dimensions) <= 0 or not all(map(math.isfinite, dimensions)):
        raise ValueError('POSITIVE_MEASURED_DIMENSIONS_REQUIRED')
    return max(dimensions[:2])


def eroded_xy_bounds(descriptor, geometry, yaw, settled_z_container, release_gap_m,
                     *, nominal_hull_margin_m=0.):
    """Exact XY translation interval for this hull and fixed directed pose.

    This hull's only sloped face is +Y/Z, so intersecting all corner halfspaces
    at fixed Z yields a rectangle. In particular, tilted enclosure corners must
    use their own Z on the chamfer; AABB-bottom substitution loses valid space.
    """
    if not descriptor or not {'floor_z', 'ceiling_z', 'length', 'width'} <= descriptor.keys():
        raise ValueError('OBSERVED_HULL_REQUIRED')
    hull = normalize_descriptor(descriptor)
    bound = placement_geometry(geometry)
    quaternion = (0., 0., math.sin(yaw/2), math.cos(yaw/2))
    center, axes = bound.at_release((0., 0., settled_z_container), quaternion, release_gap_m)
    released = box_corners(center, bound.conservative_dimensions_wdh, axes)
    nominal = box_corners((0., 0., settled_z_container), bound.measured_dimensions_wdh,
                          rotation(quaternion))
    low = np.array((-math.inf, -math.inf)); high = -low
    for corners, margin, floor_margin in ((released, 0., 0.),
                                         (nominal, nominal_hull_margin_m, 0.)):
        if (np.min(corners[:, 2]) < hull.floor_z+floor_margin-1e-9
                or np.max(corners[:, 2]) > hull.ceiling_z-margin+1e-9):
            return None
        low = np.maximum(low, (-hull.half_x+margin-np.min(corners[:, 0]),
                               -hull.half_y+margin-np.min(corners[:, 1])))
        high = np.minimum(high, (hull.half_x-margin-np.max(corners[:, 0]),
            min(y_max_at_z(hull, z, margin)-y for _, y, z in corners)))
    return None if np.any(low > high+1e-9) else (tuple(low), tuple(high))


def _components(mask):
    """4-connected native free-cell components using row-run union, no scipy."""
    parent, sizes, previous = [], [], []
    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index
    for row in mask:
        changes = np.diff(np.r_[False, row, False].astype(np.int8))
        runs = []
        for first, stop in zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)):
            index = len(parent); parent.append(index); sizes.append(int(stop-first))
            for pfirst, pstop, other in previous:
                if pfirst >= stop: break
                if pstop <= first: continue
                a, b = root(index), root(other)
                if a != b: parent[b] = a; sizes[a] += sizes[b]
            runs.append((first, stop, index))
        previous = runs
    components = [sizes[i] for i in range(len(parent)) if root(i) == i]
    return max(components, default=0), len(components)


class FrontierRanking:
    """Request-local measured topology cache, shared across bound grasps.

    Construct once from the exact admitted native surface. Never carry this
    context across a map change. Cached entries describe native footprint cell
    ranges only, so the actual geometry admission remains independent.
    """
    def __init__(self, measured_dimensions, surface):
        self.surface, self.hull = _surface(surface)
        self.dimensions = tuple(measured_dimensions)
        self.region_width = common_region_width(measured_dimensions)
        self.resolution = float(surface['resolution'])
        self.origin = np.asarray(surface_origin_xy_container(surface, legacy_origin_xy_container=None))
        self.heights = np.asarray(surface['height'], dtype=float)
        self.states = np.asarray(surface['state'])
        self.cache = {}
        self.layers = {}
        occupied = np.argwhere((self.states != 'unknown') & (self.heights > 1e-9))
        self.cargo_bounds = None if not len(occupied) else (
            self.origin+occupied.min(axis=0)*self.resolution,
            self.origin+(occupied.max(axis=0)+1)*self.resolution)

    def key(self, placement, index):
        pose = placement.container_from_box
        x, y, z = pose.translation
        yaw = 2*math.atan2(pose.quaternion_xyzw[2], pose.quaternion_xyzw[3])
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        w, d, h = self.dimensions
        half = np.array((c*w+s*d, s*w+c*d))/2
        low, high = np.array((x, y))-half, np.array((x, y))+half
        first = np.clip(np.floor((low-self.origin)/self.resolution+1e-9).astype(int), 0, self.heights.shape)
        stop = np.clip(np.ceil((high-self.origin)/self.resolution-1e-9).astype(int), 0, self.heights.shape)
        bottom = z-h/2-self.hull.floor_z
        layer = round(bottom, 9)
        region = math.floor((self.hull.half_x-x)/self.region_width+1e-9)
        expansion = 0.
        if self.cargo_bounds is not None:
            cargo_low, cargo_high = self.cargo_bounds
            expansion = float(np.prod(np.maximum(cargo_high, high)-np.minimum(cargo_low, low))
                              - np.prod(cargo_high-cargo_low))
        key = (layer, *first, *stop)
        if key not in self.cache:
            if layer not in self.layers:
                free = (self.states != 'unknown') & (self.heights <= bottom+1e-9)
                self.layers[layer] = (free, bool(free.all()))
            free, rectangular = self.layers[layer]
            x0, y0 = first; x1, y1 = stop
            if rectangular:
                # Exact topology for an empty rectangular known-free layer. A
                # rectangular footprint can split it only by spanning an axis.
                nx, ny = free.shape
                if x0 == 0 and x1 == nx:
                    areas = [nx*y0, nx*(ny-y1)]
                elif y0 == 0 and y1 == ny:
                    areas = [ny*x0, ny*(nx-x1)]
                else:
                    areas = [nx*ny-(x1-x0)*(y1-y0)]
                largest, count = max(areas), sum(a > 0 for a in areas)
            else:
                remaining = free.copy()
                remaining[x0:x1, y0:y1] = False
                largest, count = _components(remaining)
            # Boundary/observed-neighbor contact uses existing known geometry;
            # unknown columns never fabricate neighbor support or cargo.
            contact = 0
            for a, b, edge in ((x0-1, slice(y0,y1), 0), (x1, slice(y0,y1), 0),
                               (slice(x0,x1), y0-1, 1), (slice(x0,x1), y1, 1)):
                cell = a if edge == 0 else b
                if cell < 0 or cell >= free.shape[edge]:
                    contact += y1-y0 if edge == 0 else x1-x0
                else:
                    contact += int(np.count_nonzero((self.states[a,b] != 'unknown') & ~free[a,b]))
            self.cache[key] = (-largest, count, -contact)
        boundary_gap = min(low[0]+self.hull.half_x, self.hull.half_x-high[0],
                           low[1]+self.hull.half_y, self.hull.half_y-high[1])
        return (abs(bottom) > 1e-8, layer, region, *self.cache[key], boundary_gap, expansion, -x, index)


def rank_placements(placements, measured_dimensions, surface, *, ranking=None):
    """Stable floor/depth-region/compactness order; never drops an input."""
    ranker = ranking if ranking is not None else FrontierRanking(measured_dimensions, _surface(surface)[0])
    if tuple(measured_dimensions) != ranker.dimensions:
        raise ValueError('FRONTIER_RANKING_DIMENSIONS_MISMATCH')
    if ranking is not None and surface is not ranker.surface:
        raise ValueError('FRONTIER_RANKING_SNAPSHOT_MISMATCH')
    return tuple(p for _, p in sorted((ranker.key(p, i), p) for i, p in enumerate(placements)))


def bound_frontier(placements, geometry, admission, *, proposal_limit=128, ranking=None,
                   include_retained_ranking=True, stop_requested=None):
    """Augment a finite pool once per actual geometry in the pinned request.

    ``proposal_limit`` bounds NEW admission checks only. Unchecked proposals
    explicitly report incomplete search; all old targets and identities survive.
    Existing obstacle/support/free checks and native certification stay final.
    With ``include_retained_ranking=False``, ``placements`` is the untouched old
    sequence followed by the ordered additions. This avoids reranking a pool
    that the caller already ordered. ``stop_requested`` shares its deadline.
    """
    if type(proposal_limit) is not int or proposal_limit < 1:
        raise ValueError('POSITIVE_FRONTIER_PROPOSAL_LIMIT_REQUIRED')
    placements = tuple(placements)
    stop_requested = stop_requested or (lambda: False)
    stopped = False
    surface, hull = _surface(admission.surface if admission.surface is not None else admission.confirmed)
    dimensions = geometry.measured_dimensions_wdh
    geometry_digest = geometry.digest()
    ranker = ranking if ranking is not None else FrontierRanking(dimensions, surface)
    if ranker.surface is not surface or tuple(dimensions) != ranker.dimensions:
        raise ValueError('FRONTIER_RANKING_SNAPSHOT_MISMATCH')
    bounds_geometry = placement_geometry(geometry)
    existing = {p.container_from_box for p in placements}
    raw = {}
    occupied = np.argwhere((ranker.states != 'unknown') & (ranker.heights > 1e-9))
    # Distinct (height, heading) slices retain directed alternatives.
    slices = {(p.container_from_box.translation[2], p.container_from_box.quaternion_xyzw)
              for p in placements}
    for z, quaternion in sorted(slices):
        if stop_requested(): stopped = True; break
        yaw = 2*math.atan2(quaternion[2], quaternion[3])
        bounds = eroded_xy_bounds(surface['geometry_descriptor'], geometry, yaw, z,
            admission.release_gap_m, nominal_hull_margin_m=ranker.resolution)
        if bounds is None: continue
        low, high = bounds
        center, axes = bounds_geometry.at_release((0., 0., z), quaternion, admission.release_gap_m)
        corners = box_corners(center, bounds_geometry.conservative_dimensions_wdh, axes)
        envelope_low, envelope_high = corners.min(axis=0), corners.max(axis=0)
        # Hull edges, original transverse coordinates, and observed neighbor
        # edges make continuous proposals without changing lattice continuation.
        ys = {low[1], high[1], (low[1]+high[1])/2}
        ys.update(p.container_from_box.translation[1] for p in placements)
        xs = {low[0], high[0]}
        for ix, iy in occupied:
            if stop_requested(): stopped = True; break
            if ranker.heights[ix,iy]+hull.floor_z <= z-dimensions[2]/2+1e-9: continue
            cell_low = ranker.origin+np.array((ix, iy))*ranker.resolution
            cell_high = cell_low+ranker.resolution
            xs.add(float(cell_low[0]-envelope_high[0]-admission.margin[0]))
            xs.add(float(cell_high[0]-envelope_low[0]+admission.margin[0]))
            ys.add(float(cell_low[1]-envelope_high[1]-admission.margin[1]))
            ys.add(float(cell_high[1]-envelope_low[1]+admission.margin[1]))
        if stopped: break
        for x in sorted(xs):
            if stop_requested(): stopped = True; break
            if x < low[0]-1e-9 or x > high[0]+1e-9: continue
            for y in sorted(ys):
                if stop_requested(): stopped = True; break
                if y < low[1]-1e-9 or y > high[1]+1e-9: continue
                pose = Transform((x, y, z), quaternion)
                if pose in existing: continue
                identity = hashlib.sha256(repr((geometry_digest, pose)).encode()).hexdigest()[:20]
                raw[pose] = PlacementCandidate('frontier-'+identity, pose)
    # Cheap first-stage order bounds expensive topology/admission work. Native
    # resolution chooses support strata; common measured width chooses regions.
    ordered = sorted(raw.values(), key=lambda p: (
        round(p.container_from_box.translation[2]-dimensions[2]/2-hull.floor_z, 9),
        math.floor((hull.half_x-p.container_from_box.translation[0])/ranker.region_width+1e-9),
        -p.container_from_box.translation[0], p.slot_id))
    attempted, accepted = [], []
    for placement in ordered[:proposal_limit]:
        if stop_requested(): stopped = True; break
        attempted.append(placement)
        if admission.check(geometry, placement.container_from_box,
                           candidate_id=placement.slot_id)['accepted']:
            accepted.append(placement)
    new = rank_placements(accepted, dimensions, surface, ranking=ranker)
    # Avoid recomputing full-pool topology in callers: this result is request/
    # geometry scoped and must be cached, never rebuilt for each native branch.
    combined = (rank_placements((*placements, *new), dimensions, surface, ranking=ranker)
                if include_retained_ranking and not stopped else (*placements, *new))
    return FrontierResult(combined, new, len(attempted), len(attempted)-len(new),
                          ranker.region_width, stopped or len(ordered) > len(attempted))
