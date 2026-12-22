"""Frozen support settings and lease identity from Prepare to execution and replay."""
from dataclasses import asdict, replace
import hashlib
import json
from types import SimpleNamespace

import pytest

from luggage_mapping.surface import DiscrepancyReceipt, elevation_columns, freeze
from luggage_packing.continuous_support import (
    CONTINUOUS, NATIVE, prepared_elevation, support_candidate_id, support_settings)
from luggage_planning.joint_operation.admission_replay import read_object, replay_record
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from test_placement_entry_matrix import fixture, I, LIMITS, refresh_verdict


def lease(revision=3, mean=.54):
    data = fixture(revision)
    source = asdict(data.source)
    identity = {k: v for k, v in source.items() if k not in
                ('scene_revision', 'producer', 'content_sha256', 'validity_generation')}
    identity['epoch'] = int(source['epoch'])
    valid = [i % 10 >= 5 for i in range(100)]
    layer = dict(identity=identity, validity_generation=4, frame_id='container_link',
                 dimensions_xyz=[10]*3, origin_container=[-.5, -.5, .25], resolution_m=.1,
                 valid=valid, support_valid=valid, mean_z_container=[mean if v else .25 for v in valid],
                 last_stamp_ns=[10*v for v in valid], scan_count=list(map(int, valid)), var_z_m2=[0.]*100)
    digest = hashlib.sha256(elevation_columns(layer, 100, .25, 1.25)).hexdigest()
    layer['evidence_digest'] = digest
    record = dict(data.surface.record(), epoch=source['epoch'], validity_generation=4)
    metadata = dict(data.surface.confirmation(), **identity, validity_generation=4,
                    acquisition_stamp_ns=10, nx=10, ny=10, resolution=.1,
                    elevation_stats_v1=layer, elevation_evidence_digest=digest,
                    discrepancy_receipt=asdict(DiscrepancyReceipt.build(layer, valid, {})))
    surface = replace(data.surface, record_json=freeze(record), confirmation_json=freeze(metadata))
    volume = replace(data.volume, elevation_evidence_digest=digest, evidence_sources=bytes([1])*1000)
    snapshot = replace(data.snapshot, surface_content_hash=hashlib.sha256(surface.record_json).hexdigest())
    return replace(data, surface=surface, volume=volume, snapshot=snapshot)


def gate(data, **kwargs):
    return BoundPlacementAdmission(data.surface, data.volume, I, release_gap_m=.05, min_support_ratio=.8,
                                   support_policy=CONTINUOUS, **kwargs)


def test_policy_and_digest_are_independent_of_collision_content(tmp_path):
    data = lease()
    admission = gate(data, replay_store=tmp_path)
    geometry = freeze_geometry((.2, .1, .2), (0., 0., .1), (1., 0., 0., 0.), LIMITS)
    target = Transform((-.25, 0., .35), (0., 0., 0., 1.))
    detail = admission.check(geometry, target)
    assert detail['accepted'] and detail['min_support_ratio'] == .8
    assert admission.for_release(.01).support_model is admission.support_model
    record = read_object(tmp_path, detail['replay_sha256'])
    snapshot = read_object(tmp_path, record['snapshot_sha256'])
    assert replay_record(record, snapshot)['parity']
    params = dict(admission.support_params)
    candidate = support_candidate_id('selected', params)
    digest = params.pop('elevation_evidence_digest')
    assert prepared_elevation(candidate, params) == digest
    for change in (dict(min_support_ratio=.6), dict(support_policy=NATIVE),
                   dict(support_thresholds={'max_plane_rms_m': .02})):
        with pytest.raises(ValueError):
            prepared_elevation(candidate, dict(params, **change))
    record['inputs']['solver_params']['min_support_ratio'] = .6
    with pytest.raises(ValueError, match='REPLAY_SUPPORT_POLICY'):
        replay_record(record, snapshot)

    other = lease(mean=.535)
    assert data.source == other.source and digest != other.volume.elevation_evidence_digest
    # Routine live-sensor lifecycle fast path avoids redundant capture/recertification.
    capture_calls = []
    def spy_capture(deadline):
        capture_calls.append(deadline)
        return data
    assert refresh_verdict(data, data, geometry, target, admission=admission,
                           capture=spy_capture) == (True, 'PLAN_READY', [])
    assert capture_calls == []
    # When refresh actually runs (e.g. non-current source), contradictory digest on
    # the identical source still fails closed.
    assert refresh_verdict(data, other, geometry, target, admission=admission,
                           source_current=lambda *_: False) == (
        False, 'REFRESH_ELEVATION_LEASE_MISMATCH', [])
    captured = []
    runtime = SimpleNamespace(last_map=other, original_source=data.source, prepared_elevation=digest,
        support_params=params, container=I, released=False, release_gap_m=.05, margin=0., vertical_margin=0.,
        record=lambda name, body: captured.append(json.loads(body)))
    with pytest.raises(ValueError, match='ELEVATION_LEASE'):
        OperationRuntimePorts.settled_admission(runtime, other.snapshot, geometry, target)
    runtime.last_map = lease(4, mean=.535)
    assert OperationRuntimePorts.settled_admission(runtime, runtime.last_map.snapshot, geometry, target)
    assert captured[-1]['verdict']['elevation_evidence_digest'] == other.volume.elevation_evidence_digest
    assert captured[-1]['verdict']['min_support_ratio'] == .8
    ok, reason, calls = refresh_verdict(data, runtime.last_map, geometry, target, admission=admission)
    assert ok and calls == [geometry.digest()], reason


def test_continuous_refresh_admits_quantized_pixel_toggle_and_rejects_lost_support():
    data = lease(revision=3, mean=.54)
    geometry = freeze_geometry((.2, .1, .2), (0., 0., .1), (1., 0., 0., 0.), LIMITS)
    target = Transform((-.25, 0., .35), (0., 0., 0., 1.))
    admission = gate(data)
    assert admission.check(geometry, target)['accepted']

    # Newer lease where one non-protruding cell under the footprint changed state
    # while volume floor clearance and continuous_plane_contact_v2 support stay valid.
    newer = lease(revision=4, mean=.542)
    rec = newer.surface.record()
    rec['state'][2][5] = 'unknown'
    rec['confidence'][2][5] = 'unknown'
    surface_toggled = replace(newer.surface, record_json=freeze(rec))
    snap_toggled = replace(newer.snapshot,
                           surface_content_hash=hashlib.sha256(surface_toggled.record_json).hexdigest())
    fresh_toggled = replace(newer, surface=surface_toggled, snapshot=snap_toggled)
    # Legacy v1 fails closed on pixel change; continuous v2 re-evaluates BoundPlacementAdmission.
    v1_admission = BoundPlacementAdmission(data.surface, data.volume, I, release_gap_m=.05, min_support_ratio=.8)
    assert refresh_verdict(data, fresh_toggled, geometry, target, admission=v1_admission) == (
        False, 'REFRESH_PLACEMENT_SUPPORT_CHANGED', [])
    ok, reason, calls = refresh_verdict(data, fresh_toggled, geometry, target, admission=admission)
    assert ok and reason == 'PLAN_READY' and calls == [geometry.digest()]

    # Negative control: obstacle protrusion above floor still fails closed without recertifying.
    rec_bump = newer.surface.record()
    rec_bump['surface_z_container'][2][5] = .26
    surface_bump = replace(newer.surface, record_json=freeze(rec_bump))
    snap_bump = replace(newer.snapshot,
                        surface_content_hash=hashlib.sha256(surface_bump.record_json).hexdigest())
    fresh_bump = replace(newer, surface=surface_bump, snapshot=snap_bump)
    ok, reason, calls = refresh_verdict(data, fresh_bump, geometry, target, admission=admission)
    assert not ok and reason == 'REFRESH_EDGE_OCCUPIED_OVERLAP' and calls == []


def test_missing_capability_and_corrupt_elevation_are_refused():
    with pytest.raises(ValueError, match='VERIFIED_ELEVATION'):
        gate(fixture())
    data = lease()
    confirmation = data.surface.confirmation()
    confirmation['elevation_stats_v1']['mean_z_container'][5] -= .002
    with pytest.raises(ValueError, match='CROSS_LAYER'):
        gate(replace(data, surface=replace(data.surface, confirmation_json=freeze(confirmation))))
    assert support_settings(NATIVE) == {'support_policy': NATIVE}


def test_entry_phase_recorded_separately_and_recomputed_at_execution(tmp_path, monkeypatch):
    from luggage_decision_tools import input_geometry
    from luggage_planning.joint_operation.admission_replay import prepare_replay
    from luggage_planning.placement_prior.requests import admit_placement_targets

    data = lease()
    geometry = freeze_geometry((.2, .1, .2), (0., 0., .1), (1., 0., 0., 0.), LIMITS)
    target = Transform((-.25, 0., .35), (0., 0., 0., 1.))
    admission = gate(data, replay_store=tmp_path)
    verdict = admission.check(geometry, target)
    record = read_object(tmp_path, verdict['replay_sha256'])
    snapshot = read_object(tmp_path, record['snapshot_sha256'])
    assert snapshot['bearing_policy'] == 'prepare'
    assert 'bearing_policy' not in admission.support_params
    replayed, _ = prepare_replay(record, snapshot)
    assert replayed.support.bearing_policy == admission.support_model.bearing_policy == 'prepare'

    params = dict(admission.support_params)
    pinned = support_candidate_id('box', params)
    elevation = params.pop('elevation_evidence_digest')
    assert prepared_elevation(pinned, params) == elevation
    fits = []
    build = input_geometry.continuous_model

    def capture(*args, **kwargs):
        model = build(*args, **kwargs)
        fits.append(model)
        return model

    monkeypatch.setattr(input_geometry, 'continuous_model', capture)
    for _ in range(2):
        assert admit_placement_targets(data.surface, geometry.measured_dimensions_wdh, (target,),
            volume=data.volume, geometry=geometry, release_gap_m=.05, support_params=params) == (True,)
    assert len(fits) == 2 and fits[0] is not fits[1]
    assert all(model.bearing_policy == 'execute' and model.digest == elevation
               and model.thresholds == admission.support_model.thresholds for model in fits)
