"""Offline E2 window to S2 contact at one fixed, container-absolute bottom."""
from collections import Counter
from dataclasses import dataclass
from hashlib import sha256
import json
import math

from g10_planes.elevation.entry_layers import LayerIndex
from g10_planes.elevation.held_fixture import SENSOR
from g10_planes.elevation.support.measured import _cells, _height, _indices, _missing, evaluate_measured
from luggage_mapping.height_evidence import HeightEvidence
from luggage_mapping.height_rays import ErrorBudget
from luggage_mapping.snapshot import MapSnapshot, bound_surface_record
from luggage_packing.held_support import (
    Load, Scenario, SupportBody, SupportSnapshot, _evaluate_bound_support, _qualified, _valid_load,
)


@dataclass(frozen=True)
class FieldEvidence:
    """Independent replay references. The caller must supply qualified S1 and load records.

    calibration_json is the canonical S1 calibration, including the station geometry
    and error budget. The current fixture-only S1 producer cannot qualify field data.
    """
    snapshot: MapSnapshot
    calibration_json: bytes
    heights: HeightEvidence
    size_wdh: tuple[float, float, float]
    bodies: tuple[SupportBody, ...]
    load: Load
    scenarios: tuple[Scenario, ...]


def _field_missing(field, snapshot, heights, bodies, size_wdh, load, scenarios):
    if field is None:
        return ['field_calibration', 'independent_views', 'instance_evidence', 'load_evidence']
    missing = []
    if (snapshot != field.snapshot or snapshot.source.producer != 'observer'
            or snapshot.source.declared_by == 'offline-fixture'
            or snapshot.source.scene_revision == 'held-empty-s0'):
        missing.append('field_snapshot')
    if (not bodies or not load or not scenarios or size_wdh != field.size_wdh
            or load != field.load or scenarios != field.scenarios or bodies != field.bodies):
        missing.append('load_evidence')
    if not heights or not field.heights or heights.source != snapshot.source:
        return missing + ['field_calibration', 'independent_views', 'instance_evidence']

    stations = {}
    try:
        cal = json.loads(field.calibration_json)
        sensor = cal['sensor_id']
        stations = {name: tuple(origin) for name, origin in cal['stations']}
        if (not sensor or sensor == SENSOR or not cal['model_sha256']
                or not math.isfinite(cal['bias_m'])
                or not 0 < cal['max_jump_m'] <= snapshot.volume.resolution_m
                or len(stations) != len(cal['stations']) or len(set(stations.values())) < 2
                or ErrorBudget(**cal['errors']).total() is None
                or sha256(field.calibration_json).hexdigest() != heights.calibration_digest
                or heights.calibration_digest != field.heights.calibration_digest):
            missing.append('field_calibration')
    except (KeyError, ValueError, TypeError):
        missing.append('field_calibration')
        sensor = None

    ids = {b.instance_id for b in bodies or ()}
    if (not ids or not heights.layers or len(heights.layers) != len(field.heights.layers)
            or any(not layer.instance_id or layer.instance_id not in ids
                   or (layer.x, layer.y, layer.instance_id) != (ref.x, ref.y, ref.instance_id)
                   for layer, ref in zip(heights.layers, field.heights.layers))):
        missing.append('instance_evidence')
    if (not heights.layers or heights != field.heights
            or any(not layer.qualified or layer.reasons or layer.latest_conflict
                   or len({h.origin_container for h in layer.hits if h.eligible}) < 2
                   or len({h.frame_stamp_ns for h in layer.hits if h.eligible}) < 3
                   or any(h.sensor_id != sensor or stations.get(h.view_id) != h.origin_container
                          or h.instance_id != layer.instance_id or h.edge for h in layer.hits)
                   for layer in heights.layers)):
        missing.append('independent_views')
    return missing


def _field_support(snapshot, heights, center, footprint, height, bottom, scenarios, bodies, load):
    cells = tuple(_cells(snapshot, heights, center, footprint, height, bottom, scenarios,
                         {b.instance_id: b for b in bodies}))
    support = SupportSnapshot(snapshot.source.content_sha256, cells, bodies)
    result = _evaluate_bound_support(center_xy_container=center, footprint=footprint,
                                     bottom_z_container=bottom, snapshot=support, load=load,
                                     scenarios=scenarios)
    result['cell_counts'] = dict(Counter(c.kind for c in cells))
    return result


def _layers(index, heights, center, footprint, scenarios):
    """Bind each touched E2 patch back to its original S1 cells, including shifted windows."""
    # S2 includes sub-nanometre overlaps. E2 nomination masks round grid edges,
    # so use the same conservative index ranges as the continuous S2 clip.
    ox, oy = index.origin_xy_container
    ny, nx = index.native_top_z_container.shape
    pitch = index.resolution_m
    shifts = scenarios or (Scenario(),)
    xs = _indices(ox, footprint[0], center[0], [s.dx_m for s in shifts], nx, pitch)
    ys = _indices(oy, footprint[1], center[1], [s.dy_m for s in shifts], ny, pitch)
    ids = {i for y in ys for x in xs for i in index.by_xy.get((x, y), ())}
    patches = []
    referenced = set()
    for key in sorted(ids):
        proposal = index.layers[key]
        if proposal.s1_indices and heights is not None:
            for i, xy in zip(proposal.s1_indices, proposal.cells_xy, strict=True):
                sample = heights.layers[i]
                if (xy != (sample.x, sample.y) or proposal.instance_id != sample.instance_id
                        or key not in index.by_xy[xy]):
                    raise ValueError('stale_layer_index')
                referenced.add(i)
        patches.append(dict(layer_id=key, instance_id=proposal.instance_id,
                            bottom_z_range_container=proposal.bottom_z_range_container,
                            reasons=proposal.reasons))
    if heights and any(i not in referenced and h.x in xs and h.y in ys
                       for i, h in enumerate(heights.layers)):
        raise ValueError('stale_layer_index')
    return patches


def evaluate_entry_contact(snapshot: MapSnapshot, index: LayerIndex, *, center_xy_container,
                           footprint, bottom_z_container, size_wdh, heights=None, bodies=(),
                           load=None, scenarios=(), field: FieldEvidence | None = None):
    """Report guaranteed overlap only. E2 fits and bands never extend measured support."""
    controlled = snapshot.source.declared_by == 'offline-fixture' and field is None
    patches = []
    missing = []
    if (snapshot.source != index.source or snapshot.source != snapshot.volume.source
            or index.resolution_m != snapshot.volume.resolution_m
            or index.origin_xy_container != snapshot.volume.origin_container[:2]):
        missing.append('snapshot_mismatch')
    if heights and not heights.current(snapshot, index.calibration_digest):
        missing.append('unbound_height_evidence')
    if not controlled:
        missing.extend(_field_missing(field, snapshot, heights, bodies, size_wdh, load, scenarios))
    if not heights or not heights.layers:
        missing.append('height_evidence')
    if not scenarios:
        missing.append('error_bounds')
    if bottom_z_container is None or not math.isfinite(bottom_z_container):
        missing.append('fixed_bottom_required')
    if not _valid_load(load):
        missing.append('load_bounds')
    elif not bodies or any(not _qualified(b, load) for b in bodies):
        missing.append('unqualified_support')
    height = _height(size_wdh, footprint) if size_wdh and len(size_wdh) == 3 else None
    if not height:
        missing.append('unbound_box')
    try:
        if field is not None:
            bound_surface_record(snapshot.surface, snapshot.volume)
        if (bottom_z_container is not None and 'snapshot_mismatch' not in missing
                and 'unbound_height_evidence' not in missing):
            patches = _layers(index, heights, center_xy_container, footprint, scenarios)
        if missing:
            proof = _missing(missing[0])
            proof['reasons'] = missing
        elif controlled:
            proof = evaluate_measured(snapshot, heights, center_xy_container=center_xy_container,
                footprint=footprint, bottom_z_container=bottom_z_container, size_wdh=size_wdh,
                bodies=bodies, load=load, scenarios=scenarios)
        else:
            proof = _field_support(snapshot, heights, center_xy_container, footprint,
                                   height, bottom_z_container, scenarios, bodies, load)
    except (ValueError, IndexError, KeyError, OverflowError) as exc:
        proof = _missing(str(exc))
        proof['reasons'].extend(missing)
    cases = proof['scenarios']
    worst = min((i for i, case in enumerate(cases) if 'support_ratio' in case),
                key=lambda i: cases[i]['support_ratio'], default=None)
    absent = {r for case in cases for r in case.get('missing_reasons', ())}
    rejected = {r for case in cases for r in case.get('rejection_reasons', ())}
    if proof['verdict'] == 'missing':
        absent.update(set(proof['reasons']) - rejected)
    return dict(proof, layer_ids=tuple(p['layer_id'] for p in patches), layers=patches,
                source_digest=snapshot.source.content_sha256,
                calibration_digest=index.calibration_digest,
                source_kind='controlled' if controlled else 'field',
                field_status='not_evaluated' if controlled or absent else proof['verdict'],
                missing=sorted(absent), rejection_reasons=sorted(rejected),
                worst_scenario=worst, area_m2=math.prod(footprint),
                guaranteed_m2=math.prod(footprint)*proof['support_ratio'],
                requested_bottom_z_container=bottom_z_container, execution_permit=False)
