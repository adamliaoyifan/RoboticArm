"""Measured packing proposals, never motion permission or grasp pruning.

Settled poses and hull bounds are container absolute; adapted surface heights
are floor-relative. Size fields are dimensions. Hull erosion
uses the actual frozen attachment at release; every new target goes through the
existing bound admission. Old finite-domain targets survive every geometry.
"""
from .frontier_inputs import attachment_digest, reuse_bounds

from dataclasses import dataclass
import hashlib
import heapq
import math

import numpy as np

from luggage_description.container_geometry import normalize_descriptor, y_max_at_z
from luggage_description.placement_rotation import PlacementRotation, placement_rotation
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
    pose = placement.container_from_box
    height = placement_rotation(pose.quaternion_xyzw).base_size(measured_dimensions)[2]
    bottom = pose.translation[2]-height/2
    return abs(bottom-hull.floor_z) <= 1e-8


def common_region_width(measured_dimensions):
    """Maximum horizontal projection across both measured quarter-turn sizes."""
    dimensions = tuple(map(float, measured_dimensions))
    if len(dimensions) != 3 or min(dimensions) <= 0 or not all(map(math.isfinite, dimensions)):
        raise ValueError('POSITIVE_MEASURED_DIMENSIONS_REQUIRED')
    return max(dimensions[:2])


@reuse_bounds
def eroded_xy_bounds(descriptor, geometry, yaw, settled_z_container, release_gap_m,
                     *, nominal_hull_margin_m=0., depth_up=False):
    """Exact XY translation interval for this hull and fixed directed pose.

    This hull's only sloped face is +Y/Z, so intersecting all corner halfspaces
    at fixed Z yields a rectangle. In particular, tilted enclosure corners must
    use their own Z on the chamfer; AABB-bottom substitution loses valid space.
    """
    if not descriptor or not {'floor_z', 'ceiling_z', 'length', 'width'} <= descriptor.keys():
        raise ValueError('OBSERVED_HULL_REQUIRED')
    hull = normalize_descriptor(descriptor)
    bound = placement_geometry(geometry)
    quaternion = PlacementRotation(yaw, depth_up).quaternion()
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
    # Extract all horizontal runs in one NumPy pass. Padding columns delimit
    # each row independently; no diagonal or row-wrap connectivity is added.
    padded = np.zeros((mask.shape[0], mask.shape[1]+2), dtype=np.int8)
    padded[:, 1:-1] = mask
    changes = np.diff(padded, axis=1)
    row_ids, starts = np.nonzero(changes == 1)
    _, stops = np.nonzero(changes == -1)
    cursor = 0
    for row_index in range(mask.shape[0]):
        runs = []
        while cursor < len(starts) and row_ids[cursor] == row_index:
            first, stop = int(starts[cursor]), int(stops[cursor])
            cursor += 1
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
    def __init__(self, measured_dimensions, surface, *, aperture=None):
        self.surface, self.hull = _surface(surface)
        self.dimensions = tuple(measured_dimensions)
        self.region_width = common_region_width(measured_dimensions)
        self.resolution = float(surface['resolution'])
        self.origin = np.asarray(surface_origin_xy_container(surface, legacy_origin_xy_container=None))
        self.heights = np.asarray(surface['height'], dtype=float)
        self.states = np.asarray(surface['state'])
        from .remaining_space import aperture_columns
        self.opening_columns = (None if aperture is None else aperture_columns(
            aperture, self.origin, self.resolution, self.states.shape[1]))
        self.cache = {}
        self.layers = {}
        self.boundaries = {}
        self.rectangles = {}
        # One-cell-wide perimeter band of the current measured footprint.
        # A ranking scale, not a statistical accuracy or future-box assumption.
        w, d, _ = self.dimensions
        self.layout_area_tolerance_cells = math.ceil(2*(w+d)/self.resolution+4)
        occupied = np.argwhere((self.states != 'unknown') & (self.heights > 1e-9))
        self.cargo_bounds = None if not len(occupied) else (
            self.origin+occupied.min(axis=0)*self.resolution,
            self.origin+(occupied.max(axis=0)+1)*self.resolution)

    def solution_key(self, placement):
        """Compare certified solutions only; no prediction writes to the map.

        Container opening is the -X face of this packing coordinate contract.
        Opening connectivity is a 2D geometry preference, not an arm path proof.
        Cell counts are comparable within this immutable snapshot/resolution.
        """
        from luggage_planning.joint_operation.remaining_space import remaining_space_quality
        key = self.key(placement, 0)
        x, y, z = placement.container_from_box.translation
        q = placement.container_from_box.quaternion_xyzw
        orientation = placement_rotation(q)
        yaw = orientation.yaw
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        w, d, h = orientation.base_size(self.dimensions)
        half = np.array((c*w+s*d, s*w+c*d))/2
        low, high = np.array((x, y))-half, np.array((x, y))+half
        first = np.clip(np.floor((low-self.origin)/self.resolution+1e-9).astype(int), 0, self.heights.shape)
        stop = np.clip(np.ceil((high-self.origin)/self.resolution-1e-9).astype(int), 0, self.heights.shape)
        free = ((self.states != 'unknown') &
                (self.heights <= z-h/2-self.hull.floor_z+1e-9))
        free[first[0]:stop[0], first[1]:stop[1]] = False
        rectangle, opening_area = remaining_space_quality(free, self.opening_columns)
        # Replace connected-component size with rectangle/opening preferences;
        # retain fragmentation/contact/expansion and omit the exact-X tie.
        gap = self.side_gap(placement)
        score = (*key[:3], -rectangle, -opening_area, key[4],
                 gap.distance_m, -gap.overlap_m, key[6], key[7])
        return tuple(value.item() if isinstance(value, np.generic) else value for value in score)

    def side_gap(self, placement):
        from .compact_layout import MeasuredBoundaries, SideGap
        pose = placement.container_from_box
        x, y, z = pose.translation
        orientation = placement_rotation(pose.quaternion_xyzw)
        yaw = orientation.yaw
        w, d, h = orientation.base_size(self.dimensions)
        half = np.array((abs(math.cos(yaw))*w+abs(math.sin(yaw))*d,
                         abs(math.sin(yaw))*w+abs(math.cos(yaw))*d))/2
        low, high = np.array((x, y))-half, np.array((x, y))+half
        bottom = round(z-h/2-self.hull.floor_z, 9)
        if bottom not in self.boundaries:
            self.boundaries[bottom] = MeasuredBoundaries(
                self.states, self.heights, bottom, self.origin, self.resolution)
        measured = self.boundaries[bottom].gap(low, high)
        if measured is not None:
            return measured
        # Empty cargo layer: prefer an admitted hull edge; this is only a hint.
        wall = min(low[0]+self.hull.half_x, self.hull.half_x-high[0],
                   low[1]+self.hull.half_y, self.hull.half_y-high[1])
        return SideGap(max(0., float(wall)), 0., 'hull_bound_hint')

    def free_rectangles(self, bottom, stop_requested):
        from .compact_layout import maximal_free_rectangles
        layer = round(bottom, 9)
        if layer not in self.rectangles:
            free = (self.states != 'unknown') & (self.heights <= bottom+1e-9)
            rows = tuple(maximal_free_rectangles(free, stop_requested))
            if stop_requested():
                return ()  # A truncated scan must never be cached as complete.
            self.rectangles[layer] = rows
        return self.rectangles[layer]

    def region_key(self, placement):
        """Floor/layer/depth membership without computing footprint topology.

        These are exactly the first three ranking fields. Membership does not
        depend on orientation, remaining-space components or side-gap scores.
        """
        x, _, z = placement.container_from_box.translation
        height = placement_rotation(placement.container_from_box.quaternion_xyzw).base_size(self.dimensions)[2]
        bottom = z-height/2-self.hull.floor_z
        return (abs(bottom) > 1e-8, round(bottom, 9),
                math.floor((self.hull.half_x-x)/self.region_width+1e-9))

    def key(self, placement, index):
        pose = placement.container_from_box
        x, y, z = pose.translation
        orientation = placement_rotation(pose.quaternion_xyzw)
        yaw = orientation.yaw
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        w, d, h = orientation.base_size(self.dimensions)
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
        gap = self.side_gap(placement)
        return (abs(bottom) > 1e-8, layer, region, *self.cache[key][:2],
                gap.distance_m, boundary_gap, expansion, -gap.overlap_m, -x, index)


def rank_placements(placements, measured_dimensions, surface, *, ranking=None):
    """Stable floor/depth-region/compactness order; never drops an input."""
    ranker = ranking if ranking is not None else FrontierRanking(measured_dimensions, _surface(surface)[0])
    if tuple(measured_dimensions) != ranker.dimensions:
        raise ValueError('FRONTIER_RANKING_DIMENSIONS_MISMATCH')
    if ranking is not None and surface is not ranker.surface:
        raise ValueError('FRONTIER_RANKING_SNAPSHOT_MISMATCH')
    return tuple(p for _, p in sorted((ranker.key(p, i), p) for i, p in enumerate(placements)))


@dataclass(frozen=True)
class FrontierBatch:
    """One resumable work slice, not a new finite-domain or native budget.

    Check/rejection counts describe this batch. Generation/admission/work counts
    are cumulative. pending_count includes UNGENERATED proposals once axes are
    known, and is None before then; buffered_count counts constructed unchecked
    proposals. Only exhausted proves the finite proposal stream has ended.
    new_placements has the existing compactness order WITHIN this batch; batches
    themselves retain the historical raw prefix order, not global compactness.
    """
    new_placements: tuple
    checked_placements: tuple
    proposed_count: int
    rejected_count: int
    raw_generated_count: int
    admission_count: int
    work_count: int
    pending_count: int | None
    buffered_count: int
    exhausted: bool
    region_width_m: float
    preference_pruned_count: int = 0
    pruned_in_visit: int = 0
    group_pruned_in_visit: int = 0

    @property
    def search_incomplete(self):
        return not self.exhausted


class FrontierCursor:
    """Exact historical raw order, with at most one tied X row materialized.

    The immutable admission snapshot, geometry and supplied layer membership
    own this cursor. It cannot be rebound to another request/map. Array contents
    follow the existing pinned-snapshot immutability contract; replacing arrays,
    map identity, geometry or policy is explicitly refused on every advance.

    Original order is (support height, common depth region, -x, slot hash).
    Heap merging descending X axes preserves that order across directed slices.
    A tied row must finish hashing before any member can be selected; that work
    is resumable too. There is no full Cartesian list or sort.
    """
    def __init__(self, placements, geometry, admission, *, ranking=None, region=None, reject_candidate=None, reject_group=None):
        self.placements = tuple(placements)
        self.geometry, self.admission = geometry, admission
        self.region = region
        self.reject_candidate = reject_candidate
        self.reject_group = reject_group
        self.group_pruned_count = 0
        self.preference_pruned_count = 0
        self.surface, self.hull = _surface(
            admission.surface if admission.surface is not None else admission.confirmed)
        if admission.surface is None:
            admission.surface = self.surface
        self.dimensions = geometry.measured_dimensions_wdh
        self.geometry_digest = attachment_digest(geometry)
        self.ranking = ranking if ranking is not None else FrontierRanking(self.dimensions, self.surface)
        if self.ranking.surface is not self.surface or self.ranking.dimensions != self.dimensions:
            raise ValueError('FRONTIER_RANKING_SNAPSHOT_MISMATCH')
        # Private comparison bytes retain exact floating sign bits. These are
        # never deserialized; they are only a faster complete tamper signature.
        self._binding = self._snapshot_binding()
        self.raw_generated_count = self.admission_count = self.work_count = 0
        self.buffered_count = 0
        self._total_proposals = None
        self._next_check = None
        self._producer = self._events()
        self.exhausted = False

    def _snapshot_binding(self):
        import pickle
        admission, surface = self.admission, self.surface
        # One complete byte signature also catches signed zero in policy
        # values and sub-repr precision changes in NumPy origins. Comparing a
        # tuple of floats would erase sign; NumPy repr can round changed bits.
        return pickle.dumps((id(admission.confirmed), admission.confirmed.identity,
                id(admission.surface), id(surface['height']), id(surface['state']),
                surface['geometry_descriptor'], surface.get('origin_local'),
                surface.get('origin_xy'), float(surface['resolution']),
                id(admission.volume), admission.container, admission.release_gap_m,
                tuple(admission.margin), id(self.geometry), self.geometry), protocol=5)

    def _priority(self, z, x, quaternion):
        height = placement_rotation(quaternion).base_size(self.dimensions)[2]
        return (round(z-height/2-self.hull.floor_z, 9),
                math.floor((self.hull.half_x-x)/self.ranking.region_width+1e-9), -x)

    def _events(self):
        # Each old-pose / occupied-cell / Cartesian-point visit is a work event.
        # Sorting native coordinate axes and one tied row is bounded by axis
        # cardinality, never by the Cartesian product cardinality.
        existing, transverse, slices = set(), set(), {}
        for placement in self.placements:
            pose = placement.container_from_box
            existing.add(pose)
            transverse.add(pose.translation[1])
            slices.setdefault((pose.translation[2], pose.quaternion_xyzw), set()).add(pose.translation[:2])
            yield 'work', None
        occupied = np.argwhere((self.ranking.states != 'unknown') & (self.ranking.heights > 1e-9))
        bound = placement_geometry(self.geometry)
        axes, total = [], 0
        for (z, quaternion), old_xy in sorted(slices.items()):
            orientation = placement_rotation(quaternion)
            yaw = orientation.yaw
            bounds = eroded_xy_bounds(self.surface['geometry_descriptor'], self.geometry, yaw, z,
                self.admission.release_gap_m, nominal_hull_margin_m=self.ranking.resolution,
                depth_up=orientation.depth_up)
            yield 'work', None
            if bounds is None:
                continue
            low, high = bounds
            center, rotation_axes = bound.at_release((0., 0., z), quaternion, self.admission.release_gap_m)
            corners = box_corners(center, bound.conservative_dimensions_wdh, rotation_axes)
            envelope_low, envelope_high = corners.min(axis=0), corners.max(axis=0)
            ys = {low[1], high[1], (low[1]+high[1])/2}
            ys.update(transverse)
            xs = {low[0], high[0]}
            if self.region is not None:
                region_low = self.hull.half_x-(self.region+1)*self.ranking.region_width
                region_high = self.hull.half_x-self.region*self.ranking.region_width
                # Region faces are search proposals, not new physical margins.
                xs.update((max(low[0], region_low), min(high[0], region_high)))
            # Keep each work/cancellation boundary and the original arithmetic
            # order. Scalar NumPy operations avoid three temporary arrays per
            # occupied cell; the frozen slice constants need only be read once.
            heights, origin = self.ranking.heights, self.ranking.origin
            resolution, floor_z = self.ranking.resolution, self.hull.floor_z
            support_limit = z-orientation.base_size(self.dimensions)[2]/2+1e-9
            margin_x, margin_y = self.admission.margin[:2]
            for ix, iy in occupied:
                if heights[ix,iy]+floor_z > support_limit:
                    cell_x = origin[0]+ix*resolution
                    cell_y = origin[1]+iy*resolution
                    xs.add(float(cell_x-envelope_high[0]-margin_x))
                    xs.add(float((cell_x+resolution)-envelope_low[0]+margin_x))
                    ys.add(float(cell_y-envelope_high[1]-margin_y))
                    ys.add(float((cell_y+resolution)-envelope_low[1]+margin_y))
                yield 'work', None
            # Negated out-of-bound tests exactly match the historical tolerance.
            xs = sorted(x for x in xs if not (x < low[0]-1e-9 or x > high[0]+1e-9))
            ys = sorted(y for y in ys if not (y < low[1]-1e-9 or y > high[1]+1e-9))
            if self.region is not None:
                xs = [x for x in xs if self._priority(z, x, quaternion)[1] == self.region]
            x_members, y_members = set(xs), set(ys)
            removed = 0
            for x, y in old_xy:
                removed += x in x_members and y in y_members
                yield 'work', None
            total += len(xs)*len(ys)-removed
            if xs and ys:
                axes.append((z, quaternion, tuple(reversed(xs)), tuple(ys)))
        self._total_proposals = total
        heap = []
        for index, (z, quaternion, xs, ys) in enumerate(axes):
            heapq.heappush(heap, (self._priority(z, xs[0], quaternion), index, 0))
        while heap:
            priority = heap[0][0]
            row = []
            while heap and heap[0][0] == priority:
                _, index, column = heapq.heappop(heap)
                z, quaternion, xs, ys = axes[index]
                x = xs[column]
                for y in ys:
                    pose = Transform((x, y, z), quaternion)
                    candidate = None
                    if pose not in existing:
                        identity = hashlib.sha256(repr((self.geometry_digest, pose)).encode()).hexdigest()[:20]
                        candidate = PlacementCandidate('frontier-'+identity, pose)
                        row.append(candidate)
                    yield 'raw', candidate
                if column+1 < len(xs):
                    heapq.heappush(heap, (self._priority(z, xs[column+1], quaternion), index, column+1))
            # Python's stable hash tie sorting is the old raw dictionary order:
            # equal-priority slices were inserted in sorted (z, quaternion) order.
            row.sort(key=lambda p: p.slot_id)
            # A group proof uses every exact member, not a representative pose.
            # Raw construction already yielded once per point; only the shared
            # preference decision and its evidence are combined here.
            if row and self.reject_group is not None and self.reject_group(tuple(row)):
                yield 'pruned_group', len(row)
                continue
            for candidate in row:
                yield 'ready', candidate

    def advance(self, proposal_limit=128, *, work_limit=None, stop_requested=None):
        """Advance bounded work; an empty interrupted batch is not exhaustion.

        work_limit defaults to proposal_limit and is ONLY a yielding quantum.
        Neither limit discards a suffix or increases the caller's search budget.
        The caller resumes the same cursor after work or layer handoffs.
        """
        work_limit = proposal_limit if work_limit is None else work_limit
        if type(proposal_limit) is not int or proposal_limit < 1:
            raise ValueError('POSITIVE_FRONTIER_PROPOSAL_LIMIT_REQUIRED')
        if type(work_limit) is not int or work_limit < 1:
            raise ValueError('POSITIVE_FRONTIER_WORK_LIMIT_REQUIRED')
        if self._snapshot_binding() != self._binding:
            raise ValueError('FRONTIER_CURSOR_SNAPSHOT_MISMATCH')
        stop_requested = stop_requested or (lambda: False)
        checked, accepted = [], []
        begin_work = self.work_count
        begin_pruned = self.preference_pruned_count
        begin_group_pruned = self.group_pruned_count
        while not self.exhausted and len(checked)+self.preference_pruned_count-begin_pruned < proposal_limit:
            if stop_requested() or self.work_count-begin_work >= work_limit:
                break
            if self._next_check is None:
                try:
                    kind, candidate = next(self._producer)
                except StopIteration:
                    self.exhausted = True
                    break
                self.work_count += 1
                if kind == 'pruned_group':
                    self.preference_pruned_count += candidate
                    self.group_pruned_count += candidate
                    self.buffered_count -= candidate
                    continue
                if kind == 'raw':
                    self.raw_generated_count += 1
                    self.buffered_count += candidate is not None
                if kind != 'ready':
                    continue
                self._next_check = candidate
            # Keep this exact ready target if cancellation arrives after pop.
            if stop_requested():
                break
            candidate = self._next_check
            if self.reject_candidate is not None and self.reject_candidate(candidate):
                self._next_check = None
                self.preference_pruned_count += 1
                self.buffered_count -= 1
                continue
            verdict = self.admission.check(self.geometry, candidate.container_from_box,
                                           candidate_id=candidate.slot_id)
            self._next_check = None
            self.admission_count += 1
            self.buffered_count -= 1
            checked.append(candidate)
            if verdict['accepted']:
                accepted.append(candidate)
            self.exhausted = self.admission_count+self.preference_pruned_count == self._total_proposals
        pending = (None if self._total_proposals is None else self._total_proposals-self.admission_count-self.preference_pruned_count)
        if pending == 0:
            self.exhausted = True
        new = rank_placements(accepted, self.dimensions, self.surface, ranking=self.ranking)
        return FrontierBatch(new, tuple(checked), len(checked), len(checked)-len(new),
            self.raw_generated_count, self.admission_count, self.work_count, pending,
            self.buffered_count, self.exhausted, self.ranking.region_width,
            self.preference_pruned_count, self.preference_pruned_count-begin_pruned,
            self.group_pruned_count-begin_group_pruned)


def bound_frontier(placements, geometry, admission, *, proposal_limit=128, ranking=None,
                   include_retained_ranking=True, stop_requested=None):
    """Compatibility prefix wrapper; use FrontierCursor to resume the suffix.

    This wrapper preserves the old single-call admission limit and final ordering.
    Unlike advance(), it consumes as many work quanta as needed for that prefix.
    Original targets/identities survive refusals, interruption and truncation.
    """
    if type(proposal_limit) is not int or proposal_limit < 1:
        raise ValueError('POSITIVE_FRONTIER_PROPOSAL_LIMIT_REQUIRED')
    cursor = FrontierCursor(placements, geometry, admission, ranking=ranking)
    stop_requested = stop_requested or (lambda: False)
    accepted, proposed, rejected = [], 0, 0
    while proposed < proposal_limit and not cursor.exhausted and not stop_requested():
        batch = cursor.advance(proposal_limit-proposed, stop_requested=stop_requested)
        accepted.extend(batch.new_placements)
        proposed += batch.proposed_count
        rejected += batch.rejected_count
    new = rank_placements(accepted, cursor.dimensions, cursor.surface, ranking=cursor.ranking)
    stopped = stop_requested()
    combined = (rank_placements((*cursor.placements, *new), cursor.dimensions, cursor.surface,
                               ranking=cursor.ranking)
                if include_retained_ranking and not stopped else (*cursor.placements, *new))
    return FrontierResult(combined, new, proposed, rejected,
                          cursor.ranking.region_width, not cursor.exhausted)


def pair_boundary_groups(new_placements, old_placements, geometry, admission,
                         *, ranking=None, stop_requested=None, seen_poses=None, reject_candidate=None):
    """Offer a retained interior target immediately after each new boundary.

    Boundary tangency is legal to hull admission, while native mesh collision
    still owns contact decisions. Pairing makes one existing interior sample
    available before another boundary consumes a native-candidate opportunity.
    It adds no clearance margin and never removes targets from the caller's old
    pool. The nearest candidate is measured in squared native-grid distances,
    with original input order breaking ties. Every returned old target keeps its
    identity and passes this exact grasp/map's production admission.
    """
    from luggage_packing.placement_solver import _default_params, _resolved_hull_margin

    stop_requested = stop_requested or (lambda: False)
    surface, hull = _surface(admission.surface if admission.surface is not None else admission.confirmed)
    dimensions = geometry.measured_dimensions_wdh
    if ranking is not None and (ranking.surface is not surface or ranking.dimensions != dimensions):
        raise ValueError('FRONTIER_RANKING_SNAPSHOT_MISMATCH')
    resolution = float(surface['resolution'])
    region_width = common_region_width(dimensions)
    margin = _resolved_hull_margin(_default_params(), resolution)
    old = tuple(old_placements)
    eligible_slices, verdicts = {}, {}
    # A caller may own this set across ranking windows of ONE exact geometry
    # and pinned request. Sharing it across grasps would prune valid alternatives.
    groups = []
    seen = set() if seen_poses is None else seen_poses
    for boundary in new_placements:
        if stop_requested(): break
        pose = boundary.container_from_box
        if pose in seen: continue
        groups.append([boundary]); seen.add(pose)
        z = pose.translation[2]
        orientation = placement_rotation(pose.quaternion_xyzw)
        yaw = orientation.yaw
        region = math.floor((hull.half_x-pose.translation[0])/region_width+1e-9)
        slice_key = (z, pose.quaternion_xyzw)
        if slice_key not in eligible_slices:
            bounds = eroded_xy_bounds(surface['geometry_descriptor'], geometry, yaw, z,
                                      admission.release_gap_m, nominal_hull_margin_m=margin,
                                      depth_up=orientation.depth_up)
            eligible = []
            if bounds is not None:
                low, high = bounds
                for index, candidate in enumerate(old):
                    if stop_requested(): break
                    candidate_pose = candidate.container_from_box
                    x, y, candidate_z = candidate_pose.translation
                    other = placement_rotation(candidate_pose.quaternion_xyzw)
                    if (abs(candidate_z-z) > 1e-9 or other.depth_up != orientation.depth_up
                            or abs(math.remainder(other.yaw-yaw, 2*math.pi)) > 1e-9):
                        continue
                    # Strict interior on BOTH axes prevents substituting a
                    # side-wall tangent for the rejected back-wall tangent.
                    if not (low[0] < x < high[0] and low[1] < y < high[1]):
                        continue
                    candidate_region = math.floor((hull.half_x-x)/region_width+1e-9)
                    eligible.append((index, candidate, candidate_region))
            eligible_slices[slice_key] = eligible
        if stop_requested(): break
        nearest = sorted((
            (sum(((a-b)/resolution)**2 for a, b in zip(
                candidate.container_from_box.translation[:2],pose.translation[:2])), index, candidate)
            for index, candidate, candidate_region in eligible_slices[slice_key]
            if candidate_region == region and candidate.container_from_box not in seen))
        for _, _, candidate in nearest:
            if stop_requested(): break
            if reject_candidate is not None and reject_candidate(candidate):
                continue
            candidate_pose = candidate.container_from_box
            if candidate_pose not in verdicts:
                verdicts[candidate_pose] = admission.check(geometry, candidate_pose,
                    candidate_id=candidate.slot_id)['accepted']
            if verdicts[candidate_pose]:
                groups[-1].append(candidate); seen.add(candidate_pose)
                break
    return tuple(tuple(group) for group in groups)


def pair_boundary_continuations(new_placements, old_placements, geometry, admission,
                                *, ranking=None, stop_requested=None):
    """Compatibility flattening of explicit boundary/interior work groups."""
    groups = pair_boundary_groups(new_placements, old_placements, geometry, admission,
                                 ranking=ranking, stop_requested=stop_requested)
    return tuple(placement for group in groups for placement in group)


def compact_placements(placement, geometry, admission, ranking, *, stop_requested, rebind_support=False, nominal_anchors=False):
    """EMS-edge proposals for one directed support/depth slice; never a gate.

    The 2D rectangle may hide a high obstacle: every yielded pose still passes
    BoundPlacementAdmission and native full-arm/retreat checks. Existing grid
    and frontier streams remain independent, including interrupted scans.
    """
    pose = placement.container_from_box
    support = None
    if rebind_support:
        from .proposal_support import ProposalSupport
        support = ProposalSupport(ranking.surface, geometry.measured_dimensions_wdh)
    z = pose.translation[2]
    q = pose.quaternion_xyzw
    orientation = placement_rotation(q)
    yaw = orientation.yaw
    bounds = eroded_xy_bounds(ranking.surface['geometry_descriptor'], geometry, yaw, z,
        admission.release_gap_m, nominal_hull_margin_m=ranking.resolution, depth_up=orientation.depth_up)
    if bounds is None:
        return
    w, d, h = orientation.base_size(ranking.dimensions)
    bottom = z-h/2-ranking.hull.floor_z
    # Membership uses only the three existing region fields, not topology.
    source_region = ranking.region_key(placement)
    region = source_region[2]
    geometry_digest = attachment_digest(geometry)
    region_low = ranking.hull.half_x-(region+1)*ranking.region_width
    region_high = ranking.hull.half_x-region*ranking.region_width
    bound = placement_geometry(geometry)
    center, axes = bound.at_release((0., 0., z), q, admission.release_gap_m)
    corners = box_corners(center, bound.conservative_dimensions_wdh, axes)
    extent_low, extent_high = corners.min(axis=0)[:2], corners.max(axis=0)[:2]
    nominal_half = np.array((abs(math.cos(yaw))*w+abs(math.sin(yaw))*d,
                             abs(math.sin(yaw))*w+abs(math.cos(yaw))*d))/2
    proposals = {}
    for rectangle in ranking.free_rectangles(bottom, stop_requested):
        if stop_requested():
            return
        first, stop = np.array(rectangle[:2]), np.array(rectangle[2:])
        low = np.maximum(bounds[0], ranking.origin+first*ranking.resolution-extent_low+admission.margin[:2])
        high = np.minimum(bounds[1], ranking.origin+stop*ranking.resolution-extent_high-admission.margin[:2])
        low[0], high[0] = max(low[0], region_low), min(high[0], region_high)
        if np.any(low > high):
            continue
        if nominal_anchors:
            nominal_low = ranking.origin+first*ranking.resolution+nominal_half
            nominal_high = ranking.origin+stop*ranking.resolution-nominal_half
            for xx in (nominal_low[0],nominal_high[0]):
                for yy in (nominal_low[1],nominal_high[1]):
                    target = Transform((float(xx),float(yy),z),q)
                    if support is not None:target=support.rebind(target)
                    if target is None:continue
                    identity=hashlib.sha256(repr((geometry_digest,target)).encode()).hexdigest()[:20]
                    proposals[target]=PlacementCandidate('nominal-anchor-'+identity,target)
        # Four supported edge alignments; no centering-only EMS rule.
        for x in (low[0], high[0]):
            for y in (low[1], high[1]):
                target = Transform((float(x), float(y), z), q)
                if support is not None:
                    target = support.rebind(target)
                    if target is None:
                        continue
                    rebound_bounds = eroded_xy_bounds(ranking.surface['geometry_descriptor'],
                        geometry, yaw, target.translation[2], admission.release_gap_m,
                        nominal_hull_margin_m=ranking.resolution, depth_up=orientation.depth_up)
                    if rebound_bounds is None or any(not rebound_bounds[0][i]-1e-9 <= target.translation[i]
                                                      <= rebound_bounds[1][i]+1e-9 for i in range(2)):
                        continue
                identity = hashlib.sha256(repr((geometry_digest, target)).encode()).hexdigest()[:20]
                proposal = PlacementCandidate('compact-'+identity, target)
                if ((support is not None and ranking.region_key(proposal)[2] == region)
                        or (support is None and ranking.region_key(proposal) == source_region)):
                    proposals[target] = proposal
    # Sorting is local to this slice. Do not use an empty/cancelled source to
    # infer a full bin; retained coverage and bound frontier are still pending.
    yield from rank_placements(tuple(proposals.values()), ranking.dimensions,
                               ranking.surface, ranking=ranking)
