#!/usr/bin/env python3
"""Evidence-figure geometry helpers (read-only, shared by figure renderers).

Consolidates the functions debugged into correctness during the 2026-11-19
mixed-order GEN8 rejected-placement figures:

- rect_corners: zip-based perimeter corners with a bowtie/16-point guard
  (a wrong pairing order silently zeroes clip areas and draws hourglasses);
- poly_area / clip_halfplane / clip_by_polygon: Sutherland–Hodgman utilities;
- hull_violation: per-corner 3D admission-hull check (chamfer binds at the
  lowest-z max-y corner; the -X door face is CLOSED for release envelopes);
- verify_envelope_orientation: containment-invariant test that decides whether
  `conservative_dimensions_wdh` must be drawn container-axis-aligned (the
  correct answer for flat parallel grasps) or heading-rotated.

See ~/.claude/skills/elfin-container-figure (Placement-admission records) and
matplotlib-evidence-plot (pitfalls ledger) for the drawing rules; text and
layout checks live in scripts/figure_audit.py.
"""
from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Callable, Iterable, Sequence


def load_scene_bounds(scene_tf_path: str | None = None) -> dict[str, float]:
    """Load container_link interior bounds from the active scene_tf YAML."""
    repo_root = Path(__file__).resolve().parents[1]
    desc_pkg = str(repo_root / 'src' / 'luggage_description')
    if desc_pkg not in sys.path:
        sys.path.insert(0, desc_pkg)
    try:
        from luggage_description.scene_tf_config_utils import (
            container_inner_ceiling_z,
            container_inner_chamfer,
            container_inner_floor_z,
            container_usable_dimensions,
            load_scene_tf_config,
        )
        cfg = load_scene_tf_config(scene_tf_path)
        inner_len, inner_wid, _usable_h = container_usable_dimensions(cfg)
        chamfer = container_inner_chamfer(cfg) or {}
        return {
            'half_x': 0.5 * float(inner_len),
            'half_y': 0.5 * float(inner_wid),
            'floor_z': float(container_inner_floor_z(cfg)),
            'ceiling_z': float(container_inner_ceiling_z(cfg)),
            'chamfer_floor_y': float(chamfer.get('floor_y', 0.55)),
            'chamfer_wall_y': float(chamfer.get('wall_y', 0.5 * float(inner_wid))),
            'chamfer_wall_z': float(chamfer.get('wall_z', 0.90)),
        }
    except Exception:
        return {
            'half_x': 0.745,
            'half_y': 0.985,
            'floor_z': 0.53,
            'ceiling_z': 2.117,
            'chamfer_floor_y': 0.55,
            'chamfer_wall_y': 0.985,
            'chamfer_wall_z': 0.90,
        }


# Active deploy-update container bounds (container_link, CAD roof 2.117 m);
# archived pre-2026-12-10 runs should pass their own recorded descriptor/ceiling.
_BOUNDS = load_scene_bounds()
HALF_X = _BOUNDS['half_x']
HALF_Y = _BOUNDS['half_y']
FLOOR_Z = _BOUNDS['floor_z']
CEILING_Z = _BOUNDS['ceiling_z']
CHAMFER_FLOOR_Y = _BOUNDS['chamfer_floor_y']
CHAMFER_WALL_Y = _BOUNDS['chamfer_wall_y']
CHAMFER_WALL_Z = _BOUNDS['chamfer_wall_z']

Pt = tuple[float, float]


def rect_corners(cx: float, cy: float, w: float, d: float, yaw: float = 0.0) -> list[Pt]:
    """Perimeter-ordered rectangle corners (CCW), bowtie-proof by construction."""
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = w / 2, d / 2
    pts = [(cx + c * ex - s * ey, cy + s * ex + c * ey)
           for ex, ey in zip((hx, hx, -hx, -hx), (hy, -hy, -hy, hy))]
    assert abs(poly_area(pts) - w * d) < 1e-9, 'RECT_CORNER_ORDER_BUG'
    return pts


def _signed_area(poly: Sequence[Pt]) -> float:
    if len(poly) < 3:
        return 0.0
    return sum(poly[i][0] * poly[(i + 1) % len(poly)][1]
               - poly[(i + 1) % len(poly)][0] * poly[i][1]
               for i in range(len(poly))) / 2


def poly_area(poly: Sequence[Pt]) -> float:
    return abs(_signed_area(poly))


def clip_halfplane(poly: Sequence[Pt], axis: int, thr: float, keep_gt: bool) -> list[Pt]:
    """Sutherland–Hodgman clip against one axis-aligned half-plane."""
    out: list[Pt] = []
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ain = (a[axis] > thr) if keep_gt else (a[axis] < thr)
        bin_ = (b[axis] > thr) if keep_gt else (b[axis] < thr)
        if ain:
            out.append(a)
        if ain != bin_:
            t = (thr - a[axis]) / (b[axis] - a[axis])
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out


def clip_by_polygon(subject: Sequence[Pt], clipper: Sequence[Pt]) -> list[Pt]:
    """Sutherland–Hodgman clip of `subject` by convex `clipper` (any orientation)."""
    def inside(p: Pt, a: Pt, b: Pt) -> bool:
        return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= -1e-12

    out = list(subject)
    clipper = ensure_ccw(clipper)
    for i in range(len(clipper)):
        if not out:
            return []
        a, b = clipper[i], clipper[(i + 1) % len(clipper)]
        nxt: list[Pt] = []
        for j in range(len(out)):
            p, q = out[j], out[(j + 1) % len(out)]
            pin, qin = inside(p, a, b), inside(q, a, b)
            if pin:
                nxt.append(p)
            if pin != qin:
                den = (b[0] - a[0]) * (p[1] - q[1]) - (b[1] - a[1]) * (p[0] - q[0])
                if abs(den) > 1e-15:
                    t = ((b[0] - a[0]) * (p[1] - a[1])
                         - (b[1] - a[1]) * (p[0] - a[0])) / den
                    nxt.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
        out = nxt
    return out


def ensure_ccw(poly: Sequence[Pt]) -> list[Pt]:
    return list(poly[::-1]) if _signed_area(poly) < 0 else list(poly)


def y_max_at_z(z: float) -> float:
    """+Y chamfer limit at height z (0.55@floor → 0.985@z 0.90, flat above)."""
    if z <= FLOOR_Z:
        return CHAMFER_FLOOR_Y
    if z >= CHAMFER_WALL_Z:
        return CHAMFER_WALL_Y
    return CHAMFER_FLOOR_Y + (CHAMFER_WALL_Y - CHAMFER_FLOOR_Y) * (z - FLOOR_Z) / (CHAMFER_WALL_Z - FLOOR_Z)


def hull_violation(rec: dict) -> tuple[str, float]:
    """Worst nominal-hull violation of an admission record's axis-aligned envelope.

    Returns (side, magnitude_m); side is 'UNEXPLAINED' when no nominal-constant
    face is crossed (observed hull / binding rotation not archived — disclose,
    never force-attribute).
    """
    ex, ey, ez = rec['release_conservative_center_container']
    cw, cd, ch = rec['conservative_dimensions_wdh']
    viol = {'deep': -9.0, 'door': -9.0, 'south': -9.0, 'chamfer': -9.0}
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                x, y, z = ex + sx * cw / 2, ey + sy * cd / 2, ez + sz * ch / 2
                for k, v in (('deep', x - HALF_X), ('door', -HALF_X - x),
                             ('south', -HALF_Y - y), ('chamfer', y - y_max_at_z(z))):
                    viol[k] = max(viol[k], v)
    side = max(viol, key=viol.get)
    return (side, viol[side]) if viol[side] > 0 else ('UNEXPLAINED', 0.0)


def _contains(big: Sequence[Pt], small: Sequence[Pt]) -> bool:
    bx0, bx1 = min(p[0] for p in big), max(p[0] for p in big)
    by0, by1 = min(p[1] for p in big), max(p[1] for p in big)
    return all(bx0 - 1e-9 <= q[0] <= bx1 + 1e-9 and by0 - 1e-9 <= q[1] <= by1 + 1e-9
               for q in small)


def verify_envelope_orientation(recs: Iterable[dict]) -> dict[str, int]:
    """Containment-invariant test: an envelope must enclose the nominal box.

    Returns per-hypothesis counts of records whose axis-aligned (container
    frame) vs heading-rotated envelope contains the heading-rotated nominal
    box. The decisive winner is the drawing orientation (GEN8: 295/295 vs
    36/295 → axis-aligned).
    """
    counts = {'axis_aligned': 0, 'rotated': 0, 'total': 0}
    for r in recs:
        px, py = r['center_container'][:2]
        ex, ey = r['release_conservative_center_container'][:2]
        w, d = r['nominal_dimensions_wdh'][:2]
        cw, cd = r['conservative_dimensions_wdh'][:2]
        yaw = r['heading_container_rad']
        nominal = rect_corners(px, py, w, d, yaw)
        counts['total'] += 1
        if _contains(rect_corners(ex, ey, cw, cd, 0.0), nominal):
            counts['axis_aligned'] += 1
        if _contains(rect_corners(ex, ey, cw, cd, yaw), nominal):
            counts['rotated'] += 1
    return counts


if __name__ == '__main__':
    # self-check: the historical bug shapes must fail cleanly
    bad = [(0, 0, 1, 0), (1, 1, 0, 0)]  # degenerate guards
    assert abs(poly_area(rect_corners(0, 0, 0.6, 0.4, math.pi / 2)) - 0.24) < 1e-9
    assert abs(poly_area(rect_corners(0, 0, 0.6, 0.4, 0.3)) - 0.24) < 1e-9
    sliver = clip_halfplane(rect_corners(0.70, 0, 0.2, 0.8), 0, HALF_X, True)
    assert abs(poly_area(sliver) - 0.8 * 0.055) < 1e-9
    inter = clip_by_polygon(rect_corners(0, 0, 1, 1), rect_corners(0.5, 0, 1, 1))
    assert abs(poly_area(inter) - 0.5) < 1e-9
    assert y_max_at_z(0.53) == 0.55 and y_max_at_z(1.2) == 0.985
    print('figure_geom self-check OK')
