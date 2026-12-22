"""A positive fit is a diagnostic and never a cargo transition."""
from dataclasses import asdict, replace
import hashlib
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from luggage_mapping.configuration import ElevationConfig
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot, normalize_identity
from luggage_mapping.surface import elevation_columns, freeze
from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
from luggage_planning.joint_operation.settled_geometry import estimate_settled_top_container
from test_settled_geometry_qualification import fixture


def observed_top(*, stale=False, variance=.001**2):
    old, _, _, _ = fixture()
    old = replace(old, nominal_translation=(0., 0., .84))
    hull = cuboid_from_inner_size((.5, .4, .6), floor_z=.53).descriptor()
    config = ObserverConfiguration(freeze(hull), .02, 'a'*64, (25, 20, 30),
                                   elevation_stats=ElevationConfig(enabled=True))
    stamp = 3_000_000_000
    identity = normalize_identity(dict(epoch=1, map_revision=3, observed_revision=8,
        last_integrated_stamp_ns=stamp, geometry_hash=hull['geometry_hash'],
        config_digest=config.config_digest, clock_domain='ros'))
    columns = [dict(x=i%25, y=i//25, active_count=30, known_count=30,
                    has_occupied=True, top_z=1.03, has_measured_top=True, measured_top_z=1.018)
               for i in range(500)]
    states = [1]*(500*24) + [2]*500 + [1]*(500*5)
    layer = dict(identity=identity, validity_generation=7, frame_id='container_link',
                 origin_container=[-.25, -.2, .53], dimensions_xyz=[25, 20, 30], resolution_m=.02,
                 valid=[True]*500, mean_z_container=[1.026-.007*(i%25-12)*.02 for i in range(500)],
                 last_stamp_ns=[stamp-1_000_000_001 if stale else stamp]*500,
                 var_z_m2=[float(np.float32(variance))]*500, scan_count=[3]*500)
    data = elevation_columns(layer, 500, .53, 1.13)
    layer['evidence_digest'] = hashlib.sha256(data).hexdigest()
    snap = assemble_snapshot(config, identity, 7, columns, states, scene_revision='scene',
        request_id='test', evidence_sources=[1]*len(states), elevation_stats_v1=layer)
    return old, snap


@pytest.mark.parametrize('stale', [False, True])
def test_runtime_records_bound_estimate_without_changing_authority(stale):
    old, snap = observed_top(stale=stale)
    before = old.state_json(), snap.surface.identity
    ports = object.__new__(OperationRuntimePorts)
    ports.cargo_authority = old
    ports.settled_spatial_model = None
    ports.deadline = float('inf')
    ports.cancelled = lambda: False
    ports.release_top_gate_source = snap.source
    recorded = {}
    ports.record = lambda name, data: recorded.update({name: json.loads(data)})
    result = ports.qualify_settled(snap, None)
    assert not result.qualified and result.authority is old and ports.cargo_authority is old
    assert (old.state_json(), snap.surface.identity) == before
    assert set(recorded) == {'settled_geometry_qualification.json'}
    estimate = recorded['settled_geometry_qualification.json']['settled_top_estimate_container']
    assert estimate['valid'] == (not stale)
    assert estimate['snapshot_identity'] == asdict(snap.source)
    assert estimate['evidence_digest'] == snap.volume.elevation_evidence_digest
    assert estimate['source_kind'] == 'elevation_stats_v1'
    if stale:
        assert estimate['plane_z_at_center_container'] is None
    else:
        assert estimate['expected_top_z_container'] == pytest.approx(1.04)
        assert estimate['plane_z_at_center_container'] == pytest.approx(1.026)
        assert estimate['delta_z_m'] == pytest.approx(-.014)
        assert estimate['mean_var_z_m2'] == pytest.approx(.001**2 / 3)  # variance of three-scan mean
        assert estimate['inlier_ratio'] == 1.
        assert estimate['plane_rms_m'] < 1e-12


def test_noisy_means_and_mismatched_snapshot_are_invalid():
    old, snap = observed_top(variance=3 * .012**2)  # 12 mm RMS of the mean
    estimate = estimate_settled_top_container(old, snap)
    assert not estimate['valid'] and estimate['reason'] == 'TOP_RMS_EXCEEDED'
    newer = replace(snap, source=replace(snap.source, observed_revision=9))
    assert estimate_settled_top_container(old, newer)['reason'] == 'CROSS_LAYER_REVISION_MISMATCH'


def test_tampered_mask_cannot_be_used_outside_its_lease():
    old, snap = observed_top(stale=True)
    metadata = snap.surface.confirmation()
    metadata['elevation_stats_v1']['support_valid'] = [True]*500
    changed = replace(snap, surface=replace(snap.surface, confirmation_json=freeze(metadata)))
    assert not estimate_settled_top_container(old, changed)['valid']


@pytest.mark.parametrize('fault', [None, 'tilt', 'sparse', 'rough', 'rms', 'no_samples'])
def test_legacy_settled_fit_and_rejections(fault):
    old, observed, _, _ = fixture()
    x, y = np.indices((20, 20))
    z_container = .686 + .007*(x-9.5)*.02
    limits = {}
    if fault == 'tilt':
        z_container = .70 + .055*(y-9.5)*.02
    elif fault == 'sparse':
        z_container[x < 10] = np.nan
    elif fault == 'rough':
        z_container += np.where((x+y)%2, .012, -.012)
    elif fault == 'rms':
        z_container += np.where((x+y)%2, .002, -.002)
        limits['max_rms_m'] = .001
    metadata = {} if fault == 'no_samples' else dict(measured_top_z_container=z_container)
    observed.surface = NS(confirmation=lambda: metadata, record=lambda: dict(
        resolution_m=.02, origin_xy_container=(.30, .30), state=np.full(x.shape, 'occupied'),
        confidence=np.full(x.shape, 'sensor')))
    estimate = estimate_settled_top_container(old, observed, **limits)
    json.dumps(estimate, allow_nan=False)
    assert estimate['valid'] == (fault is None)
    if fault is None:
        assert estimate['plane_z_at_center_container'] == pytest.approx(.686)
        assert estimate['mean_var_z_m2'] is None
        assert estimate['source_kind'] == 'measured_top_z_container'
        assert len(estimate['evidence_digest']) == 64
    if fault == 'tilt':
        assert estimate['reason'] == 'TOP_TILT_EXCEEDED'
    if fault == 'rms':
        assert estimate['reason'] == 'TOP_RMS_EXCEEDED'


def test_layer_three_search_moves_without_changing_nominal_delta_or_authority():
    old, snap, _, _ = fixture()
    # A 34 mm residual is outside the nominal search band, but within 20 mm
    # of the prediction. It must still be reported against the nominal top.
    old = replace(old, nominal_translation=(.5, .5, 1.10))
    grid = dict(resolution_m=.02, origin_xy_container=(.3, .3), state=[['occupied']*20]*20,
                confidence=[['sensor']*20]*20)
    stats = dict(valid=[True]*400, support_valid=[True]*400, mean_z_container=[1.266]*400,
                 var_z_m2=[0.]*400, evidence_digest='d'*64)
    snap.surface = NS(record=lambda: grid, confirmation=lambda: dict(elevation_stats_v1=stats))
    before = old.state_json()
    assert not estimate_settled_top_container(old, snap)['valid']
    result = estimate_settled_top_container(old, snap, predicted_settlement_interval_m=(.024, .029))
    assert result['valid'] and result['expected_top_z_container'] == pytest.approx(1.30)
    assert result['delta_z_m'] == pytest.approx(-.034)
    assert old.state_json() == before
