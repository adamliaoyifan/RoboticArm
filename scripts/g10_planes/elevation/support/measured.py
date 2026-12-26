"""Bind S1 controlled optical evidence to a fixed S2 held-box request.

Coordinates and cell bounds are container-absolute metres on the S0 20 mm
grid. Only measured, qualified upper faces can contribute contact. This
offline decision grants no collision exception, execution or field authority.
"""
from collections import Counter, defaultdict
from dataclasses import replace
import math

import numpy as np

from g10_planes.elevation.held_fixture import CAMERA, fixture_calibration
from g10_planes.elevation.support.fixtures import controlled_load
from luggage_mapping.height_evidence import HeightEvidence
from luggage_mapping.height_rays import ErrorBudget
from luggage_mapping.placement_surface import _check_geometry
from luggage_mapping.snapshot import MapSnapshot, bound_surface_record
from luggage_packing.held_support import Cell, SupportSnapshot, evaluate_support


def _missing(reason):
    return dict(verdict='missing', reasons=[reason], support_ratio=0.,
                bottom_z_container=None, contact_interval_z_container=None,
                scenarios=[], attempts=[], cell_counts={})


def _bound(snapshot, evidence):
    if not isinstance(snapshot, MapSnapshot) or not isinstance(evidence, HeightEvidence):
        return False
    source = snapshot.source
    if (source.producer != 'observer' or source.scene_revision != 'held-empty-s0'
            or source.initialization_id != 'held-s0-initial' or source.declared_by != 'offline-fixture'
            or source.observed_revision < 3 or snapshot.volume.resolution_m != .02):
        return False
    try:
        record = bound_surface_record(snapshot.surface, snapshot.volume)
        _check_geometry(snapshot.volume, source, record)
    except (ValueError, KeyError, TypeError):
        return False
    # Reconstruct the calibration of the static, quantization-only fixture
    # from its independent view origins. Never accept a digest on its own.
    stations = sorted({(hit.view_id, hit.origin_container)
                       for layer in evidence.layers for hit in layer.hits if hit.eligible})
    if [name for name, _ in stations] != ['left', 'right'] or stations[0][1] == stations[1][1]:
        return False
    calibration = replace(fixture_calibration(), stations=tuple(stations),
                          errors=ErrorBudget(0., 0., 0., CAMERA['depth_scale_m']/2, 0.))
    return evidence.current(snapshot, calibration.digest)


def _height(size_wdh, footprint):
    w, d, h = size_wdh
    if tuple(footprint) in ((w, d), (d, w)):
        return h
    if tuple(footprint) in ((w, h), (h, w)):
        return d
    return None


def _indices(origin, width, center, shifts, count, pitch):
    left, right = center+min(shifts)-width/2, center+max(shifts)+width/2
    lo = math.floor((left-origin)/pitch)
    hi = math.ceil((right-origin)/pitch)
    # Rounding the quotient can omit a cell clipped by a single ulp.
    # Expand the search only. The continuous clip still uses the exact edges.
    if origin+lo*pitch > left:
        lo -= 1
    if origin+hi*pitch < right:
        hi += 1
    return range(max(0, lo), min(count, hi))


def _current_layer(layer, last_stamp):
    hits = layer.hits
    return (layer.qualified and not layer.reasons and layer.acquisitions >= 3 and layer.views >= 2
            and len({h.frame_stamp_ns for h in hits if h.eligible}) >= 3
            and len({h.view_id for h in hits if h.eligible}) >= 2
            and all(h.instance_id == layer.instance_id and not h.edge for h in hits)
            and max(h.stamp_ns for h in hits) == layer.latest_stamp_ns == last_stamp)


def _cells(snapshot, evidence, center, footprint, height, bottom, scenarios, bodies):
    v = snapshot.volume
    nx, ny, nz = v.dimensions_xyz
    ox, oy, oz = v.origin_container
    step = v.resolution_m
    # A known noncontact column must cover the complete lower guard and box.
    # The subsequent S3 volume and motion checks still own release and sweep.
    down = max(s.down_m + abs(s.common_z_m) for s in scenarios)
    up = max(s.up_m + abs(s.common_z_m) for s in scenarios)
    first = math.floor((bottom-down-oz)/step) - 1
    stop = math.ceil((bottom+height+up-oz)/step)
    if first < 0 or stop > nz:
        raise ValueError('guard_outside_volume')
    states = np.frombuffer(v.states, dtype=np.uint8).reshape(nz, ny, nx)
    sources = np.frombuffer(v.evidence_sources, dtype=np.uint8).reshape(states.shape)
    active = np.asarray(v.active, dtype=bool).reshape(states.shape)
    free = active & (states == 1) & ((sources == 1) | (sources == 2))
    columns = defaultdict(list)
    for layer in evidence.layers:
        columns[layer.x, layer.y].append(layer)
    x_indices = _indices(ox, footprint[0], center[0], [s.dx_m for s in scenarios], nx, step)
    y_indices = _indices(oy, footprint[1], center[1], [s.dy_m for s in scenarios], ny, step)
    for x in x_indices:
        for y in y_indices:
            rect = (ox+x*step, oy+y*step, ox+(x+1)*step, oy+(y+1)*step)
            layers = columns.get((x, y), ())
            if len(layers) > 1 or any(l.latest_conflict is not None for l in layers):
                yield Cell(rect, 'conflict')
                continue
            layer = layers[0] if layers else None
            if layer and layer.raw_high_z_container > bottom:
                high = layer.raw_high_z_container
                yield Cell(rect, 'obstacle', high, high)
                continue
            if layer and not _current_layer(layer, snapshot.source.last_integrated_stamp_ns):
                yield Cell(rect, 'unknown')
                continue
            occupied = np.flatnonzero(states[first:stop, y, x] == 2)
            if not len(occupied):
                clear = free[first:stop, y, x].all()
                if layer and (layer.high_z_container is None
                              or layer.high_z_container >= oz+first*step):
                    clear = False  # absent native return in a claimed bearing layer
                yield Cell(rect, 'hole' if clear else 'unknown')
                continue
            k = first + int(occupied[-1])
            top = oz + (k+1)*step
            if top > bottom:
                yield Cell(rect, 'obstacle', oz+k*step, top)
                continue
            if (not layer or not active[k, y, x] or sources[k, y, x] != 1
                    or not free[k+1:stop, y, x].all()
                    or math.floor((layer.raw_high_z_container-oz)/step) != k):
                yield Cell(rect, 'unknown')
                continue
            body = bodies.get(layer.instance_id)
            low, high = layer.low_z_container, layer.high_z_container
            if (body is None or low is None or high is None
                    or not low <= layer.z_container <= high
                    or any(bottom > low+s.common_z_m+body.closure_m-s.up_m for s in scenarios)):
                # An occupied guard cell cannot silently become a noncontact hole.
                yield Cell(rect, 'unknown')
                continue
            yield Cell(rect, 'surface', low, high, layer.instance_id)


def evaluate_measured(snapshot, evidence, *, center_xy_container, footprint, bottom_z_container,
                      size_wdh, bodies, load, scenarios):
    """Check one exact orthogonal pose on a controlled S0/S1 acquisition."""
    if not _bound(snapshot, evidence):
        return _missing('unbound_height_evidence')
    if (not scenarios or bottom_z_container is None or not bodies or load is None
            or size_wdh is None or len(size_wdh) != 3 or footprint is None or len(footprint) != 2
            or center_xy_container is None or len(center_xy_container) != 2
            or not load.weight_n or len(load.weight_n) != 2):
        return _missing('incomplete_request')
    height = _height(size_wdh, footprint)
    weight = controlled_load(size_wdh).weight_n[0]
    if not height or not load.weight_n[0] <= weight <= load.weight_n[1]:
        return _missing('unbound_box')
    try:
        cells = tuple(_cells(snapshot, evidence, center_xy_container, footprint, height,
                             bottom_z_container, scenarios, {b.instance_id: b for b in bodies}))
    except (ValueError, OverflowError):
        return _missing('invalid_guard')
    support = SupportSnapshot(snapshot.source.content_sha256, cells, tuple(bodies), controlled=True)
    result = evaluate_support(center_xy_container=center_xy_container, footprint=footprint,
                              bottom_z_container=bottom_z_container, snapshot=support,
                              load=load, scenarios=scenarios)
    result['cell_counts'] = dict(Counter(c.kind for c in cells))
    return result
