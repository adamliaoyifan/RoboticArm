"""Read-only, user-selected plane proposals. Never issues production placement slots."""
from dataclasses import dataclass
from hashlib import sha256
import json
import math

import numpy as np

from luggage_description.container_geometry import normalize_descriptor
from luggage_mapping.source import OperationMapSource
from luggage_mapping.placement_surface import derive_placement_surface
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_packing.placement_query import DIRECTED_PLACEMENT_YAWS

from .contracts import Transform, finite_tuple
from .plane_windows import Window, coverage_grid, envelope_for, hull_margin, lifted_clearance, obstruction
from .requests import admit_placement_targets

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

    @property
    def truncated(self):
        return len(self.shortlist) < len(self.ranked)


def rank(proposals, limit):
    if type(limit) is not int or not 1 <= limit <= 32:
        raise ValueError('candidate limit must be 1..32')
    ordered = sorted(proposals, key=lambda p: (
        -p.margin_m, -p.coverage, p.window.y, p.window.x, p.window.angle))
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
    return tuple(ordered), tuple(ordered[i] for i in sorted(picked))


def _windows(env, band, estimated, exact, dimensions, bottom, on_window):
    res = env.resolution_m
    ox, oy, _ = env.origin_xyz
    for yaw in DIRECTED_PLACEMENT_YAWS[:2]:
        angle = round(math.degrees(yaw))
        width, depth = dimensions[:2] if angle == 0 else dimensions[1::-1]
        dx, dy = width / res, depth / res
        w, h = math.ceil(dx), math.ceil(dy)
        if w > band.shape[1] or h > band.shape[0]:
            continue
        area = coverage_grid(estimated, dx, dy)
        measured = coverage_grid(band, dx, dy)
        contact = coverage_grid(exact, dx, dy)
        # Materialize individual windows below threshold only when tracing the full grid.
        indices = np.ndindex(area.shape) if on_window is not None else zip(*np.nonzero(area >= MIN_COVERAGE))
        for j, i in indices:
            x, y = int(i), int(j)
            center = (ox + (x + w / 2) * res, oy + (y + h / 2) * res, bottom + dimensions[2] / 2)
            window = Window(x, y, w, h, angle, center)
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


def _evaluate(snapshot, surface, plane, dimensions, padding, on_window):
    """Low-level geometry, also used by the offline fixed-mask counterfactual."""
    hull = normalize_descriptor(json.loads(snapshot.surface.confirmation_json)['geometry_descriptor'])
    env = envelope_for(snapshot.volume, surface.ceiling_z_container_m, dimensions[2])
    # F05A's 10 mm grid places the nominal bottom at the upper edge of the measured band.
    res = env.resolution_m
    level = round((plane.reference_z_m - surface.floor_z_container_m) / res) + 1
    bottom = surface.floor_z_container_m + level * res
    band = plane.band_mask
    exact = band & (abs(surface.surface_z_container - bottom) <= 1e-9)
    rows = list(_windows(env, band, band | plane.mask4, exact, dimensions, bottom, on_window))
    poses = []
    for window, *_ in rows:
        half = math.radians(window.angle) / 2
        poses.append(Transform(window.center, (0., 0., math.sin(half), math.cos(half))))
    verdicts = []
    if poses:
        admit_placement_targets(snapshot.surface, dimensions, poses, volume=snapshot.volume,
                                on_verdict=verdicts.append)
    proposals = []
    for (window, metrics, dx, dy), verdict in zip(rows, verdicts, strict=True):
        margin = hull_margin(band[window.region], dx, dy, res)
        contact_margin = hull_margin(exact[window.region], dx, dy, res)
        metrics.update(margin_m=margin, contact_margin_m=contact_margin)
        reason = _inspect(env, hull, window, metrics, verdict, level, dimensions, padding, margin)
        if on_window is not None:
            on_window(window, metrics, reason)
        if reason is None:
            proposals.append(Proposal(window, metrics['coverage'], metrics['measured'], margin,
                                      metrics['contact'], contact_margin, verdict['reason']))
    return bottom, env.digest, proposals


def study_plane(snapshot, selection, dimensions, *, padding_m, limit=8, on_window=None):
    """Bind a fresh observer snapshot. A cell number or cached mask alone is insufficient."""
    size = finite_tuple(dimensions, 3, 'measured dimensions')
    if min(size) <= 0 or not math.isfinite(padding_m) or padding_m <= 0:
        raise ValueError('positive dimensions and configured planar padding required')
    if not math.isclose(snapshot.volume.resolution_m, .010, rel_tol=0, abs_tol=1e-12):
        raise ValueError('G10 study requires 10 mm cells')
    surface = derive_placement_surface(snapshot, expected_source=selection.source)
    if select_plane(surface, selection.plane_id) != selection:
        raise ValueError('SELECTED_PLANE_CHANGED')
    plane = estimate_plane(surface, snapshot.volume, selection.plane_id)
    bottom, digest, candidates = _evaluate(snapshot, surface, plane, size, padding_m, on_window)
    return Study(selection, plane.reference_z_m, bottom, plane.peak_to_valley_mm,
                 digest, size, padding_m, *rank(candidates, limit))
