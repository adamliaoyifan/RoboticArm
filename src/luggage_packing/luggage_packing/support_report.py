"""Diagnostic support geometry. Inference never updates a surface or grants admission."""
from dataclasses import asdict

import numpy as np
from scipy.spatial import ConvexHull

from .clearance_report import clearance_report
from .horizontal_contact_support import HorizontalContactSupport, HEIGHT_NUMERIC_EPSILON_M


def _span(mask, edges, cross):
    # True padding closes unsupported runs even at the two outer edges.
    transitions = np.diff(np.pad(mask.astype(int), ((0, 0), (1, 1)), constant_values=1))
    rows, starts = np.nonzero(transitions < 0)
    ends = np.nonzero(transitions > 0)[1]
    if not rows.size:
        return dict(length_m=0., segment=None)
    lengths = edges[ends] - edges[starts]
    i = lengths.argmax()
    mid = cross[rows[i]:rows[i]+2].mean()
    return dict(length_m=lengths[i], segment=[[edges[j], mid] for j in (starts[i], ends[i])])


def _geometry(mask, x, y, center):
    sx = _span(mask, x, y)
    sy = _span(mask.T, y, x)
    if sy['segment']:
        sy['segment'] = [p[::-1] for p in sy['segment']]
    result = dict(x=sx, y=sy, hull=[], margin_m=None)
    rows = np.flatnonzero(mask.any(axis=1))
    if not rows.size:
        return result
    # A row's extreme rectangles contain all potential hull vertices of that row.
    a = x[mask[rows].argmax(axis=1)]
    b = x[mask.shape[1]-mask[rows, ::-1].argmax(axis=1)]
    points = np.vstack([np.column_stack([u, v]) for u in (a, b)
                        for v in (y[rows], y[rows+1])])
    polygon = points[ConvexHull(points).vertices]
    edges = np.roll(polygon, -1, axis=0)-polygon
    relative = center-polygon
    t = np.clip((relative*edges).sum(axis=1)/(edges**2).sum(axis=1), 0, 1)
    distance = np.linalg.norm(relative-edges*t[:, None], axis=1).min()
    inside = (edges[:, 0]*relative[:, 1] >= edges[:, 1]*relative[:, 0]).all()
    result.update(hull=polygon.tolist(), margin_m=0. if distance <= 1e-12 else
                  distance if inside else -distance)
    return result


class SupportReporter:
    """Bind one immutable observation and its envelope. Boxes are container XYZ min/max."""

    def __init__(self, surface, volume, hypotheses, envelope):
        self.surface = surface
        self.env = envelope
        self.planes = {}
        self.res = surface.resolution_m
        self.origin = np.asarray(surface.origin_xy_m)
        nx, ny, nz = volume.dimensions_xyz
        if (surface.source != volume.source or str(surface.source) != envelope.source
                or self.res != volume.resolution_m or self.res != envelope.resolution_m
                or volume.origin_container != (*self.origin, surface.floor_z_container_m)
                or volume.origin_container != envelope.origin_xyz
                or surface.ceiling_z_container_m != envelope.ceiling_z
                or surface.state.shape != (ny, nx) or envelope.states.shape != (nz, ny, nx)
                or not np.array_equal(envelope.active.ravel(), volume.active)
                or not np.array_equal(envelope.states.ravel(), np.frombuffer(volume.states, 'u1'))):
            raise ValueError('support source or volume mismatch')
        for plane in hypotheses:
            if plane.source != surface.source:
                raise ValueError('plane source mismatch')
            self.planes[plane.plane_id] = plane
        self.heights = surface.surface_z_container - surface.floor_z_container_m
        self.contact = HorizontalContactSupport(dict(resolution=self.res, nx=nx, ny=ny,
            height=self.heights.T, state=surface.state.T, origin_local=self.origin))

    def _clip(self, box):
        region, edges = [], []
        for axis, n in enumerate(self.heights.shape[::-1]):
            low, high = box[:, axis]
            grid = self.origin[axis] + self.res*np.arange(n+1)
            start = max(0, grid.searchsorted(low+1e-12, side='right')-1)
            stop = min(n, grid.searchsorted(high-1e-12))
            region.append(slice(start, stop))
            edges.append(np.clip(grid[start:stop+1], low, high))
        x, y = edges
        return tuple(region[::-1]), x, y, np.outer(np.diff(y), np.diff(x))

    def coverage(self, nominal, plane_id):
        """Measured, primary and sensitivity fractions for a validated candidate."""
        box = np.asarray(nominal)
        region, _, _, weight = self._clip(box)
        p = self.planes[plane_id]
        area = np.prod((box[1]-box[0])[:2])
        band = p.band_mask[region]
        return tuple(weight[m].sum()/area for m in
                     (band, band | p.mask4[region], band | p.mask8[region]))

    def report(self, nominal, release=None, *, infer=True):
        box = np.asarray(nominal, float)
        clearance = clearance_report(self.env, box, release, source=str(self.surface.source))
        center = box.mean(axis=0)[:2]
        footprint = (box[1]-box[0])[:2]
        bottom = box[0, 2]-self.surface.floor_z_container_m
        area = footprint.prod()
        native = self.contact.evaluate(center, footprint, bottom, .60)
        region, x, y, weight = self._clip(box)
        gap = bottom-self.heights[region]
        known = self.surface.state[region] != 'unknown'
        contact = (abs(gap) <= HEIGHT_NUMERIC_EPSILON_M) & (known | (abs(bottom) <= HEIGHT_NUMERIC_EPSILON_M))
        near = known & (gap >= -1e-12) & (gap <= .010+1e-12)
        planes = {}
        for key, p in self.planes.items():
            band = p.band_mask[region]
            extra = p.mask4[region] & ~band & infer
            union = band | extra
            conflict = p.conflict[region] & extra
            estimated = weight[union].sum()/area
            planes[key] = dict(measured=weight[band].sum()/area,
                inferred=weight[extra].sum()/area, estimated=estimated,
                estimated8=weight[band | (p.mask8[region] & infer)].sum()/area,
                passes_coverage=bool(estimated >= .60-1e-12),
                unexplained_m2=max(0., area-weight[union].sum()),
                has_conflict=bool(conflict.any()), conflict_m2=weight[conflict].sum(),
                geometry=_geometry(union, x, y, center), band=band, extra=extra,
                conflict=conflict, inferred_gap_m=box[0, 2]-p.z_container_m[region][extra])
        return dict(native=native, clearance=asdict(clearance), planes=planes,
            native_geometry=_geometry(contact, x, y, center), near=weight[near].sum()/area,
            area_m2=area, weights_m2=weight, contact=contact, x_edges_m=x, y_edges_m=y,
            center_of_mass='not_evaluated', load_capacity='not_evaluated')
