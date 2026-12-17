"""Read-only, user-selected plane proposals. Never issues production placement slots."""
from collections import Counter
from dataclasses import dataclass, field, replace
from hashlib import sha256
import json
import math

import numpy as np

from luggage_description.container_geometry import normalize_descriptor
from luggage_description.placement_rotation import PlacementRotation
from luggage_mapping.source import OperationMapSource
from luggage_mapping.placement_surface import derive_placement_surface
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_packing.placement_query import DIRECTED_PLACEMENT_YAWS

from .contracts import finite_tuple
from .plane_windows import Window, coverage_grid, envelope_for, hull_margin, lifted_clearance, obstruction
from .requests import _placement_admission

MIN_COVERAGE = 0.50
# Only these support diagnostics may differ in a study. All body cells must still be free.
_SUPPORT_FAILURES = {'unknown_above_floor', 'insufficient_support', 'support_centre_outside_polygon'}


@dataclass(frozen=True)
class Selection:
    source: OperationMapSource
    plane_id: int
    mask_sha256: str


def select_plane(surface, plane_id):
    if type(plane_id) is not int or plane_id <= 0:
        raise ValueError('NO_MEASURED_PLANE')
    mask = surface.plane_id == plane_id
    if not mask.any():
        raise ValueError('NO_MEASURED_PLANE')
    return Selection(surface.source, plane_id, sha256(mask.tobytes()).hexdigest())


@dataclass(frozen=True)
class Proposal:
    window: Window
    coverage: float
    measured: float
    margin_m: float
    contact: float
    contact_margin_m: float | None
    production_reason: str | None

    @property
    def headings_deg(self):
        return self.window.angle, self.window.angle + 180


@dataclass(frozen=True)
class Study:
    selection: Selection
    reference_z_m: float
    bottom_z_m: float
    peak_to_valley_mm: float
    envelope_digest: str
    dimensions: tuple
    padding_m: float
    ranked: tuple[Proposal, ...]
    shortlist: tuple[Proposal, ...]
    rejections: dict[str, Counter] = field(default_factory=dict, hash=False)
    depth_up_envelope_digest: str | None = None

    @property
    def truncated(self):
        return len(self.shortlist) < sum(not p.window.depth_up for p in self.ranked)


def _ordered(proposals):
    return tuple(sorted(proposals, key=lambda p: (
        -p.margin_m, -p.coverage, p.window.y, p.window.x, p.window.angle)))


def rank(proposals, limit):
    if type(limit) is not int or not 1 <= limit <= 32:
        raise ValueError('candidate limit must be 1..32')
    ordered = _ordered(proposals)
    # Reserve one per feasible footprint, retaining the global order within the shortlist.
    picked = set()
    for angle in ((0, 90) if limit >= 2 else ()):
        first = next((i for i, p in enumerate(ordered) if p.window.angle == angle), None)
        if first is not None:
            picked.add(first)
    for i in range(len(ordered)):
        if len(picked) >= limit:
            break
        picked.add(i)
    return ordered, tuple(ordered[i] for i in sorted(picked))


def _windows(env, band, estimated, exact, dimensions, bottom, on_window, *,
             depth_up=False, rejections=None):
    res = env.resolution_m
    ox, oy, _ = env.origin_xyz
    for yaw in DIRECTED_PLACEMENT_YAWS[:2]:
        angle = round(math.degrees(yaw))
        rotation = PlacementRotation(yaw, depth_up)
        width, depth, height = rotation.extents(dimensions)
        rejected = Counter()
        if rejections is not None:
            rejections[rotation.pose_id] = rejected
        dx, dy = width / res, depth / res
        w, h = math.ceil(dx), math.ceil(dy)
        if w > band.shape[1] or h > band.shape[0]:
            continue
        area = coverage_grid(estimated, dx, dy)
        excluded = int(np.count_nonzero(area < MIN_COVERAGE))
        if excluded:
            rejected['coverage'] = excluded
        measured = coverage_grid(band, dx, dy)
        contact = coverage_grid(exact, dx, dy)
        # Materialize individual windows below threshold only when tracing the full grid.
        indices = np.ndindex(area.shape) if on_window is not None else zip(*np.nonzero(area >= MIN_COVERAGE))
        for j, i in indices:
            x, y = int(i), int(j)
            center = (ox + (x + w / 2) * res, oy + (y + h / 2) * res, bottom + height / 2)
            window = Window(x, y, w, h, angle, center, depth_up)
            metrics = dict(coverage=float(area[j, i]), measured=float(measured[j, i]),
                           contact=float(contact[j, i]))
            if metrics['coverage'] < MIN_COVERAGE:
                on_window(window, metrics, 'coverage')
                continue
            yield window, metrics, dx, dy


def _inspect(env, hull, window, metrics, verdict, level, size, padding, margin):
    region = np.s_[level:level + env.required_cells, window.y:window.y + window.depth,
                   window.x:window.x + window.width]
    reason = verdict['reason']
    blocked = obstruction(env, region)
    metrics.update(production_reason=reason, production_accepted=verdict['accepted'],
                   nominal_block=blocked, penetration_columns=verdict.get('penetration_columns'))
    if window.depth_up:
        # The manual geometry verdict never authorizes a production side pose.
        metrics.update(study_reason=reason, production_accepted=False,
                       production_reason='nonhorizontal_placement_target')
    if blocked:
        return 'nominal_' + blocked
    if reason and reason not in _SUPPORT_FAILURES:
        return reason
    if verdict.get('penetration_columns'):
        return 'penetration'
    if margin is None or margin <= 0:
        return 'outside_measured_center'
    release, approach = lifted_clearance(env, hull, window, size, level, padding)
    metrics.update(release_block=release, approach_block=approach)
    if release:
        return 'release_' + release
    if approach:
        return 'approach_' + approach
    return None


def _evaluate(snapshot, surface, plane, dimensions, padding, on_window, *,
              depth_up=False, rejections=None, admission=None):
    """Low-level geometry, also used by the offline fixed-mask counterfactual."""
    hull = normalize_descriptor(json.loads(snapshot.surface.confirmation_json)['geometry_descriptor'])
    height = PlacementRotation(0., depth_up).base_size(dimensions)[2]
    env = envelope_for(snapshot.volume, surface.ceiling_z_container_m, height)
    # F05A's 10 mm grid places the nominal bottom at the upper edge of the measured band.
    res = env.resolution_m
    level = round((plane.reference_z_m - surface.floor_z_container_m) / res) + 1
    bottom = surface.floor_z_container_m + level * res
    band = plane.band_mask
    exact = band & (abs(surface.surface_z_container - bottom) <= 1e-9)
    rows = list(_windows(env, band, band | plane.mask4, exact, dimensions, bottom, on_window,
                         depth_up=depth_up, rejections=rejections))
    if rows and admission is None:
        admission = _placement_admission(snapshot.surface, dimensions, snapshot.volume,
                                         allow_depth_up=depth_up)
    proposals = []
    for window, metrics, dx, dy in rows:
        pose = window.pose(window.angle)
        verdict = admission.pose_verdict(pose.translation, pose.quaternion_xyzw)
        margin = hull_margin(band[window.region], dx, dy, res)
        contact_margin = hull_margin(exact[window.region], dx, dy, res)
        metrics.update(margin_m=margin, contact_margin_m=contact_margin)
        reason = _inspect(env, hull, window, metrics, verdict, level, dimensions, padding, margin)
        if on_window is not None:
            on_window(window, metrics, reason)
        if reason and rejections is not None:
            rejections[window.pose_id][reason] += 1
        if reason is None:
            proposals.append(Proposal(window, metrics['coverage'], metrics['measured'], margin,
                                      metrics['contact'], contact_margin, metrics['production_reason']))
    return bottom, env.digest, proposals


def _selected_surface(snapshot, selection):
    surface = derive_placement_surface(snapshot, expected_source=selection.source)
    if select_plane(surface, selection.plane_id) != selection:
        raise ValueError('SELECTED_PLANE_CHANGED')
    return surface, estimate_plane(surface, snapshot.volume, selection.plane_id)


def _append_side(snapshot, surface, plane, study, on_window, admission=None):
    rejected = dict(study.rejections)
    _, digest, candidates = _evaluate(snapshot, surface, plane, study.dimensions, study.padding_m,
                                      on_window, depth_up=True, rejections=rejected, admission=admission)
    return replace(study, ranked=study.ranked + _ordered(candidates), rejections=rejected,
                   depth_up_envelope_digest=digest)


def append_depth_up(snapshot, study, *, on_window=None):
    """Extend the catalog after automatic search without spending its time budget."""
    surface, plane = _selected_surface(snapshot, study.selection)
    if study.depth_up_envelope_digest is not None:
        return study
    return _append_side(snapshot, surface, plane, study, on_window)


def study_plane(snapshot, selection, dimensions, *, padding_m, limit=8, on_window=None,
                include_depth_up=False):
    """Bind a fresh observer snapshot. A cell number or cached mask alone is insufficient."""
    size = finite_tuple(dimensions, 3, 'measured dimensions')
    if min(size) <= 0 or not math.isfinite(padding_m) or padding_m <= 0:
        raise ValueError('positive dimensions and configured planar padding required')
    if not math.isclose(snapshot.volume.resolution_m, .010, rel_tol=0, abs_tol=1e-12):
        raise ValueError('G10 study requires 10 mm cells')
    surface, plane = _selected_surface(snapshot, selection)
    rejected = {}
    admission = None
    if include_depth_up:
        admission = _placement_admission(snapshot.surface, size, snapshot.volume, allow_depth_up=True)
    bottom, digest, candidates = _evaluate(snapshot, surface, plane, size, padding_m, on_window,
                                           rejections=rejected, admission=admission)
    study = Study(selection, plane.reference_z_m, bottom, plane.peak_to_valley_mm,
                  digest, size, padding_m, *rank(candidates, limit), rejections=rejected)
    if include_depth_up:
        return _append_side(snapshot, surface, plane, study, on_window, admission)
    return study
