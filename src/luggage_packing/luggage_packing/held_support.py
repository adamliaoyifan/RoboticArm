"""Isolated offline support evidence for a known, oriented rectangular bottom.

All poses and heights are container-absolute metres. Orthogonal orientation
is already applied to footprint and CoM bounds. The frozen scenarios must
enumerate every possible joint pose and common-mode error of the fixture.
No result grants collision exceptions, known volume, or execution permission.
"""

from dataclasses import dataclass
import math

from luggage_packing.held_reactions import Load, Rect, SupportBody, reactions


@dataclass(frozen=True)
class Cell:
    bounds_xy_container: Rect
    kind: str  # surface, hole (certified clear), obstacle, unknown, conflict
    low_z_container: float | None = None
    high_z_container: float | None = None
    instance_id: str | None = None


@dataclass(frozen=True)
class SupportSnapshot:
    source_digest: str
    cells: tuple[Cell, ...]
    supports: tuple[SupportBody, ...]
    controlled: bool = False


@dataclass(frozen=True)
class Scenario:
    dx_m: float = 0.
    dy_m: float = 0.
    common_z_m: float = 0.
    down_m: float = 0.
    up_m: float = 0.


# A few arithmetic ulps cover subtraction of clipped edges at nonzero origins.
# No positional, sensor or collision tolerance is added to the patches.
MIN_RATIO = .6 - 8*math.ulp(.6)


def _finite(*values):
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def _rect(rect, *, point_ok=False):
    if rect is None or len(rect) != 4 or not _finite(*rect):
        return False
    x, y, xx, yy = rect
    return (x <= xx and y <= yy) if point_ok else (x < xx and y < yy)


def _valid_load(load):
    if not isinstance(load, Load) or not _rect(load.com_offsets_m, point_ok=True):
        return False
    limits = (load.max_span_m, load.max_seam_m, load.max_bending_nm,
              load.max_transfer_n, load.max_differential_m, load.lateral_ratio)
    w = load.weight_n
    return (w is not None and len(w) == 2 and _finite(*w, *limits)
            and 0 < w[0] <= w[1] and min(limits) >= 0)


def _qualified(body, load):
    if (body.chain_verified is not True or body.material_in_domain is not True
            or not _rect(body.base_xy_container)):
        return False
    limits = (body.compression_m, body.closure_m, body.min_reaction_n,
              body.remaining_n, body.max_pressure_pa, body.static_friction, body.max_settlement_m)
    w = body.qualified_weight_n
    return (w is not None and len(w) == 2 and _finite(*w, *limits, body.stiffness_pa_per_m)
            and w[0] <= load.weight_n[0] <= load.weight_n[1] <= w[1]
            and body.stiffness_pa_per_m > 0 and min(limits) >= 0)


def _gaps(rectangles, domain, axis):
    """Sweep parallel strips, reporting uncovered intervals and double counts."""
    other = 1-axis
    events = {}
    for i, r in enumerate((*rectangles, domain)):
        events.setdefault(r[other], []).append(i)
        events.setdefault(r[other+2], []).append(i)
    edges = sorted(events)
    active = set()
    gaps, overlap, span = [], False, 0.
    for start, stop in zip(edges, edges[1:]):
        active.symmetric_difference_update(events[start])
        active.discard(len(rectangles))
        cursor = domain[axis]
        intervals = sorted((rectangles[i][axis], rectangles[i][axis+2]) for i in active)
        for left, right in [*intervals, (domain[axis+2], domain[axis+2])]:
            if left < cursor:
                overlap = True
            if left > cursor:
                span = max(span, left-cursor)
                gaps.append((cursor, start, left, stop) if axis == 0
                            else (start, cursor, stop, left))
            cursor = max(cursor, right)
    return gaps, overlap, span


def _clip(center, footprint, snapshot, shift, bodies, load):
    x, y = center[0]+shift.dx_m, center[1]+shift.dy_m
    w, d = footprint[0]/2, footprint[1]/2
    domain = x-w, y-d, x+w, y+d
    clipped, surfaces, holes, missing, problems = [], [], [], [], set()
    lower = None
    for cell in snapshot.cells:
        a, b, c, e = cell.bounds_xy_container
        rect = max(a, x-w), max(b, y-d), min(c, x+w), min(e, y+d)
        if rect[0] >= rect[2] or rect[1] >= rect[3]:
            continue
        clipped.append(rect)
        if cell.kind == 'hole':
            holes.append(rect)
            continue
        lo, hi = cell.low_z_container, cell.high_z_container
        if cell.kind not in ('surface', 'obstacle') or not _finite(lo, hi) or lo > hi:
            problems.add('height_conflict' if cell.kind == 'conflict' else 'unknown_height')
            missing.append(rect)
            continue
        body = None
        if cell.kind == 'surface':
            body = bodies.get(cell.instance_id)
            if not body or not _qualified(body, load):
                missing.append(rect)
                problems.add('unqualified_support:'+str(cell.instance_id))
                body = None
        # The same load qualification must cover BOTH closure and compression.
        floor = hi + shift.common_z_m + shift.down_m - (body.compression_m if body else 0.)
        lower = max(lower, floor) if lower is not None else floor
        ceiling = lo + shift.common_z_m + body.closure_m - shift.up_m if body else None
        possible = hi + shift.common_z_m + body.closure_m + shift.down_m if body else None
        surfaces.append((rect, cell.instance_id if body else None, floor, ceiling, possible))
    gaps, overlap, _ = _gaps(clipped, domain, 0)
    if gaps:
        problems.add('uncovered_footprint')
        missing.extend(gaps)
    if overlap:
        problems.add('ambiguous_overlap')
    return dict(center=(x, y), domain=domain, lower=lower, surfaces=surfaces,
                holes=holes, missing=missing, problems=problems)


def _check_height(h, view, area, bodies, load):
    contact = {}
    errors, missing = set(), set(view['problems'])
    interference, ambiguous = [], []
    for rect, key, floor, ceiling, possible in view['surfaces']:
        if floor > h:
            interference.append(rect)
            errors.add('interference')
        if key is None:
            continue
        contact.setdefault(key, [])
        if floor <= h <= ceiling:
            contact[key].append(rect)
        elif floor <= h <= possible:
            # An unmodelled optional reaction could unload a guaranteed pad.
            ambiguous.append(rect)
            missing.add('ambiguous_contact:'+key)
    if len(contact) > 2:
        missing.add('unsupported_count')
    for key, patches in contact.items():
        if not patches:
            errors.add('suspended:'+key)
    rectangles = [r for group in contact.values() for r in group]
    ratio = math.fsum((r[2]-r[0])*(r[3]-r[1]) for r in rectangles)/area
    if 'ambiguous_overlap' in missing:
        ratio = 0.
    max_ratio = ratio + math.fsum((r[2]-r[0])*(r[3]-r[1]) for r in ambiguous)/area
    if ratio < MIN_RATIO:
        errors.add('insufficient_support')
    if max_ratio < MIN_RATIO and not view['problems']:
        errors.add('insufficient_possible_area')
    span = max(_gaps(rectangles, view['domain'], axis)[2] for axis in (0, 1))
    if span > load.max_span_m:
        errors.add('span')
    result = dict(center_xy_container=view['center'], contact_xy_container=contact,
                  holes_xy_container=view['holes'], missing_xy_container=view['missing']+ambiguous,
                  interference_xy_container=interference, support_ratio=min(1., ratio),
                  span_m=span, mechanics='not_evaluated')
    if 1 <= len(contact) <= 2 and all(contact.values()) and 'ambiguous_overlap' not in missing:
        values, faults = reactions(view['center'], contact, bodies, load)
        result.update(values, mechanics='rejected' if faults else 'proved')
        errors.update(faults)
    result.update(missing_reasons=sorted(missing), rejection_reasons=sorted(errors))
    return result


def evaluate_support(*, center_xy_container, footprint, bottom_z_container,
                     snapshot: SupportSnapshot, load: Load, scenarios: tuple[Scenario, ...]):
    """Test the exact requested H, or search common interval endpoints if None."""
    if not snapshot or snapshot.controlled is not True or not snapshot.source_digest:
        return _incomplete('unqualified_source')
    return _evaluate_bound_support(center_xy_container=center_xy_container, footprint=footprint,
                                   bottom_z_container=bottom_z_container, snapshot=snapshot,
                                   load=load, scenarios=scenarios)


def _incomplete(reason):
    return dict(verdict='missing', reasons=[reason], support_ratio=0.,
                bottom_z_container=None, contact_interval_z_container=None, scenarios=[], attempts=[])


def _evaluate_bound_support(*, center_xy_container, footprint, bottom_z_container,
                            snapshot: SupportSnapshot, load: Load, scenarios: tuple[Scenario, ...]):
    """Shared mechanics after the controlled or offline field adapter checks the source."""
    if not _valid_load(load):
        return _incomplete('missing_load_bounds')
    if (center_xy_container is None or footprint is None
            or len(center_xy_container) != 2 or len(footprint) != 2
            or not _finite(*center_xy_container, *footprint) or min(footprint) <= 0
            or (bottom_z_container is not None and not _finite(bottom_z_container))):
        return _incomplete('invalid_pose')
    if not scenarios or any(not _finite(s.dx_m, s.dy_m, s.common_z_m, s.down_m, s.up_m)
                            or min(s.down_m, s.up_m) < 0 for s in scenarios):
        return _incomplete('missing_error_bounds')
    if snapshot.cells is None or any(not _rect(c.bounds_xy_container) for c in snapshot.cells):
        return _incomplete('invalid_cell')
    if snapshot.supports is None:
        return _incomplete('missing_supports')
    bodies = {body.instance_id: body for body in snapshot.supports}
    if len(bodies) != len(snapshot.supports) or not all(bodies):
        return _incomplete('ambiguous_support_id')
    views = [_clip(center_xy_container, footprint, snapshot, s, bodies, load)
             for s in scenarios]
    lower = max((v['lower'] for v in views if v['lower'] is not None), default=None)
    if lower is None:
        # With no measured height, even selecting a candidate is unjustified.
        result = _incomplete('no_bounded_surface')
        result['scenarios'] = [dict(missing_xy_container=v['missing'],
                                    holes_xy_container=v['holes']) for v in views]
        result['reasons'] += sorted(set.union(*(v['problems'] for v in views)))
        if not any(v['problems'] for v in views):
            result.update(verdict='rejected', reasons=['insufficient_support'])
        return result

    endpoints = {ceiling for v in views for _, _, _, ceiling, _ in v['surfaces']
                 if ceiling is not None}
    # At least one patch on each side must close in every scenario.
    side_ceilings = []
    for v in views:
        by_instance = {}
        for _, key, _, ceiling, _ in v['surfaces']:
            if key is not None:
                by_instance.setdefault(key, []).append(ceiling)
        side_ceilings.extend(max(row) for row in by_instance.values())
    heights = ([bottom_z_container] if bottom_z_container is not None else
               sorted({lower, *(value for value in endpoints if value >= lower)}))
    attempts, best = [], None
    for h in heights:
        checks = [_check_height(h, v, math.prod(footprint), bodies, load) for v in views]
        errors = set.union(*(set(c['rejection_reasons']) for c in checks))
        missing = set.union(*(set(c['missing_reasons']) for c in checks))
        if side_ceilings and min(side_ceilings) < lower:
            errors.add('empty_height_interval')
        ratio = min(c['support_ratio'] for c in checks)
        if not errors and not missing:
            verdict = 'proved'
        elif missing and not {'interference', 'insufficient_possible_area'} & errors:
            verdict = 'missing'
        else:
            verdict = 'rejected'
        # Preserve this contact set over the entire closed interval.
        upper = min((ceil for v in views for _, _, floor, ceil, _ in v['surfaces']
                     if ceil is not None and floor <= h <= ceil), default=None)
        interval = None
        if (upper is not None and not missing and h >= lower
                and all(h <= ceiling for ceiling in side_ceilings)):
            # Lowering H could reintroduce a reaction on a previously clear pad.
            changes = any(lower <= possible < h for v in views
                          for _, _, _, _, possible in v['surfaces'] if possible is not None)
            interval = (h if changes else lower, upper)
        summary = dict(verdict=verdict, reasons=sorted(errors | missing),
                       support_ratio=ratio, bottom_z_container=h,
                       contact_interval_z_container=interval)
        attempts.append(summary)
        if best is None or ratio > best['support_ratio'] or verdict == 'proved':
            best = dict(summary, scenarios=checks)
        if verdict == 'proved':
            break
    return dict(best, attempts=attempts)
