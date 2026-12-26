"""Offline model of a rigid platen on qualified, self-levelling elastic pads.

Each pad closes its certified height tolerance before loading. Under a common
small rigid displacement d(x,y), its pressure is k*d. This restricted model
has a unique reaction distribution and no unmeasured stiffness degrees of
freedom. A lifting corner invalidates the assumed contact set.
"""

from dataclasses import dataclass
from itertools import product
import math

import numpy as np


Rect = tuple[float, float, float, float]  # x_min, y_min, x_max, y_max


@dataclass(frozen=True)
class SupportBody:
    instance_id: str
    base_xy_container: Rect  # certified stable centre-of-pressure domain
    stiffness_pa_per_m: float
    compression_m: float
    closure_m: float
    min_reaction_n: float
    remaining_n: float
    max_pressure_pa: float
    static_friction: float
    max_settlement_m: float
    chain_verified: bool
    material_in_domain: bool
    qualified_weight_n: tuple[float, float]


@dataclass(frozen=True)
class Load:
    weight_n: tuple[float, float]
    com_offsets_m: Rect  # relative to the requested, already oriented centre
    max_span_m: float
    max_seam_m: float
    max_bending_nm: float
    max_transfer_n: float
    max_differential_m: float
    lateral_ratio: float  # certified shear demand / applied normal load


def _margin(rectangles, points):
    """Signed minimum edge distance to the convex hull of clipped rectangles."""
    vertices = sorted({p for r in rectangles for p in product(r[::2], r[1::2])})

    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])

    def half(ordered):
        chain = []
        for p in ordered:
            while len(chain) >= 2 and cross(chain[-2], chain[-1], p) <= 0:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    hull = half(vertices) + half(reversed(vertices))
    return min(cross(a, b, p) / math.dist(a, b)
               for a, b in zip(hull, hull[1:]+hull[:1]) for p in points)


def _stiffness(rectangles, k, center):
    """Integrate k [1,x,y]^T [1,x,y] exactly, including within-pad inertia."""
    bounds = np.asarray(rectangles) - (*center, *center)
    sizes = bounds[:, 2:] - bounds[:, :2]
    centres = (bounds[:, 2:] + bounds[:, :2])/2
    basis = np.column_stack((np.ones(len(centres)), centres))
    weights = k * sizes.prod(axis=1)
    matrix = (basis.T * weights) @ basis
    matrix[1, 1] += weights @ (sizes[:, 0]**2 / 12)
    matrix[2, 2] += weights @ (sizes[:, 1]**2 / 12)
    return matrix, basis, sizes


def _seam(rectangles):
    """Bound the gap between two disjoint rectangular bearing strips."""
    strips = []
    for patches in rectangles:
        x0, y0, x1, y1 = np.asarray(patches).T
        area = (x1-x0) @ (y1-y0)
        box = (min(x0), min(y0), max(x1), max(y1))
        if not math.isclose(area, (box[2]-box[0])*(box[3]-box[1]), rel_tol=1e-12):
            return None
        strips.append(box)
    a, b = strips
    # Require a straight seam along the full common edge.
    for i, j in ((0, 1), (1, 0)):
        if a[j::2] == b[j::2]:
            return max(a[i]-b[i+2], b[i]-a[i+2], 0.)
    return None


def reactions(center, contact, bodies, load):
    """Check all vertices of the weight and projected-CoM uncertainty box."""
    errors = set()
    com = tuple(product(load.com_offsets_m[::2], load.com_offsets_m[1::2]))
    patches = [p for side in contact.values() for p in side]
    margin = _margin(patches, [(center[0]+x, center[1]+y) for x, y in com])
    centre_ok = _margin(patches, [center]) >= 0
    if not centre_ok:
        errors.add('centre_outside')
    if margin <= 0:
        errors.add('com_boundary')
    result = dict(stability_margin_m=margin, centre_in_support_polygon=centre_ok,
                  reactions_n={}, peak_pressure_pa={}, settlement_m={}, base_margin_m={})
    models = {key: _stiffness(rects, bodies[key].stiffness_pa_per_m, center)
              for key, rects in contact.items()}
    total = sum(model[0] for model in models.values())
    forces = np.array([(w, w*x, w*y) for w, (x, y) in product(load.weight_n, com)]).T
    if not np.isfinite(total).all() or np.linalg.cond(total) > 1e12:
        return result, errors | {'ill_conditioned_balance'}
    disp = np.linalg.solve(total, forces)
    if not np.allclose(total @ disp, forces, atol=1e-10, rtol=1e-12):
        return result, errors | {'force_moment_balance'}
    settlements = []
    for key, (matrix, basis, sizes) in models.items():
        body = bodies[key]
        reaction, mx, my = matrix @ disp
        average = basis @ disp
        variation = (sizes/2) @ abs(disp[1:])
        # An affine pressure attains both extrema at patch corners.
        low = float((average-variation).min())
        high = float((average+variation).max())
        peak = high * body.stiffness_pa_per_m
        result['reactions_n'][key] = (float(reaction.min()), float(reaction.max()))
        result['peak_pressure_pa'][key] = peak
        result['settlement_m'][key] = (low, high)
        settlements.extend((average-variation, average+variation))
        if low <= 0 or reaction.min() < body.min_reaction_n:
            errors.add('insufficient_reaction:'+key)
        if high > body.max_settlement_m:
            errors.add('settlement:'+key)
        if peak > body.max_pressure_pa:
            errors.add('pressure:'+key)
        if reaction.max() > body.remaining_n:
            errors.add('capacity:'+key)
        if load.lateral_ratio >= body.static_friction:
            errors.add('slip:'+key)
        if reaction.min() > 0:
            x, y = center[0]+mx/reaction, center[1]+my/reaction
            x0, y0, x1, y1 = body.base_xy_container
            base_margin = float(min(x.min()-x0, x1-x.max(), y.min()-y0, y1-y.max()))
            result['base_margin_m'][key] = base_margin
            if base_margin <= 0:
                errors.add('tipping:'+key)
        if len(contact) == 2:
            transfer = float(abs(reaction - forces[0]/2).max())
            result['transfer_n'] = max(result.get('transfer_n', 0.), transfer)
            if transfer > load.max_transfer_n:
                errors.add('transfer')
    if len(contact) == 2:
        seam = _seam(contact.values())
        result['seam_m'] = seam
        if seam is None:
            errors.add('unsupported_seam_geometry')
        else:
            bending = seam * load.weight_n[1]  # full load at the longest lever
            result['bending_bound_nm'] = bending
            if seam > load.max_seam_m:
                errors.add('seam')
            if bending > load.max_bending_nm:
                errors.add('bending')
        differential = float(np.ptp(np.vstack(settlements), axis=0).max())
        result['differential_m'] = differential
        if differential > load.max_differential_m:
            errors.add('differential_settlement')
    return result, errors
