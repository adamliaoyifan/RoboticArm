"""Synthetic sensor columns. No inference of missing contact from a neighbouring plane."""
from dataclasses import asdict
import math
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_packing.continuous_support import (
    CONTINUOUS, ContinuousPlaneContact, SupportThresholds, bounded_layers, physical_patches)
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_packing.placement_volume_query import KnownFreeVolume

PRIOR = dict(yaw_rad=0., kind='body_slope', uncertainty_rad=.01, confidence=.9)
CARRIED = dict(PRIOR, yaw_rad=math.pi)


def fixture(fault='', *, scan_count=None, scan_std=0., **limits):
    from luggage_decision_tools.input_geometry import rectangles
    shape = (20, 20)
    state = np.full(shape, 'occupied')
    top = np.full(shape, .79)
    z = np.full(shape, .775)
    valid = np.ones(shape, dtype=bool)
    grid = np.ones((40, 20, 20), dtype=np.uint8)
    grid[12] = 2
    sources = np.ones_like(grid)
    if fault == 'unknown':
        state[10, 10] = 'unknown'
    if fault == 'higher':
        top[10, 10] = .81
    if fault == 'stale':
        valid[:] = False
    if fault == 'hole':
        valid[10, 10] = False
    if fault == 'model':
        sources[12] = 5
    if fault == 'free':
        state[:] = 'free'
    if fault == 'tilt':
        z += .00045*(np.arange(20)[:, None]-9.5)
    if fault == 'rough':
        z += .004*(2*(np.indices(shape).sum(axis=0) % 2)-1)
    if fault == 'step':
        z[10:] += .012
    if fault == 'centre':
        valid[9:] = False
    layer = dict(valid=[True]*400, support_valid=valid.ravel(order='F').tolist(),
                 evidence_digest='b'*64, mean_z_container=z.ravel(order='F').tolist(),
                 var_z_m2=[scan_std**2]*400)
    if scan_count is not None:
        layer['scan_count'] = np.broadcast_to(scan_count, shape).ravel(order='F').tolist()
    descriptor = cuboid_from_inner_size((.4, .4, .8), floor_z=.53).descriptor()
    surface = dict(resolution=.02, nx=20, ny=20, inner_size=[.4, .4, .8],
                   origin_local=[-.2, -.2], geometry_descriptor=descriptor,
                   observer_source=dict(content_sha256='a'*64),
                   height=top-.53, surface_z_container=top, state=state,
                   confidence=np.full(shape, 'sensor'), elevation_stats_v1=layer,
                   elevation_evidence_digest=layer['evidence_digest'])
    volume = SimpleNamespace(dimensions_xyz=(20, 20, 40), resolution_m=.02,
        origin_container=(-.2, -.2, .53), source=SimpleNamespace(content_sha256='a'*64),
        elevation_evidence_digest='b'*64, states=grid.tobytes(), evidence_sources=sources.tobytes())
    params = SupportThresholds(**limits)
    placed = [dict(id='lower', lower=[-.2, -.2, .53], upper=[.2, .2, .78])]
    patches = list(physical_patches(surface, volume, placed, {'lower': PRIOR}, params, rectangles, .03))
    if fault == 'forecast':
        patches[0].update(predicted=True, observed=False)
    model = ContinuousPlaneContact(surface, clearance=None, patches=patches,
                                   thresholds=params, min_support_ratio=.6)
    verifier = KnownFreeVolume(dict(nx=20, ny=20, nz=40, resolution=.02, origin_xy=[-.2, -.2],
                                    floor_z=.53, states=grid.tobytes()))
    return SelectedPoseAdmission(surface, (.20, .16, .1), volume_verifier=verifier, support_model=model,
        params=dict(support_policy=CONTINUOUS, support_thresholds=asdict(params), bearing_direction=CARRIED))


def test_exact_contact_interval_clipping_and_anti_parallel():
    gate = fixture('hole')
    assert gate.support.patches == fixture('hole').support.patches
    pose = gate.candidate((.003, .007, .84), 0.)
    result = gate.explain(pose)
    assert result['accepted'] and result['centre_in_support_polygon']
    assert result['supported_area_m2'] == pytest.approx(.20*.16-.02**2)
    assert result['bottom_z_floor_relative_container_m'] == pytest.approx(.26)
    assert result['physical_z_container'] == pytest.approx(.775)
    assert result['predicted_settlement_interval_m'] == pytest.approx([.015]*2)
    assert gate(gate.candidate((.003, .007, .84), math.pi)) == 'stack_direction_mismatch'
    assert gate(gate.candidate((.003, .007, .83), 0.)) == 'edge_occupied_overlap'
    assert fixture(max_predicted_settlement_m=.014)(pose) == 'insufficient_support'


@pytest.mark.parametrize('fault,reason', [
    ('unknown', 'unknown_above_floor'), ('free', 'unknown_above_floor'), ('higher', 'edge_occupied_overlap'),
    *[(f, 'insufficient_support') for f in ('stale', 'model', 'tilt', 'rough', 'step', 'centre')]])
def test_invalid_contact_cannot_earn_area(fault, reason):
    gate = fixture(fault)
    assert gate(gate.candidate((0., 0., .84), 0.)) == reason


def test_forecasts_and_mixed_capabilities():
    with pytest.raises(ValueError, match='PROVENANCE'):
        fixture('forecast')
    gate = fixture()
    del gate.surface['elevation_stats_v1']
    with pytest.raises(ValueError, match='VERIFIED_ELEVATION'):
        SelectedPoseAdmission(gate.surface, gate.size, volume_verifier=gate.volume,
                              support_policy=CONTINUOUS, support_model=gate.support)


def test_bounded_span_does_not_chain_over_a_step():
    samples = np.array([.785, .770, .778, .789, .786])
    assert [x.tolist() for x in bounded_layers(samples, .01)] == [[1, 2], [0, 4, 3]]
    gate = fixture('step')
    layers = [p['layer_id'] for p in gate.support.patches if p.get('support_valid')]
    assert layers.count(1) == layers.count(2) == 200


@pytest.mark.parametrize('bevel', [.7696, .7698])
def test_bevel_shift_cannot_split_the_dominant_top(bevel):
    samples = np.array([.7801, .7797, bevel, .7801, .7799])
    assert [x.tolist() for x in bounded_layers(samples, .01)] == [[2], [1, 4, 0, 3]]


@pytest.mark.parametrize('scan_std', [.0031, .010])
def test_only_uncertainty_of_the_mean_decreases_with_history(scan_std):
    gate = fixture(scan_count=64, scan_std=scan_std)
    pose = gate.candidate((0., 0., .84), 0.)
    assert gate.explain(pose)['accepted']
    assert gate.explain(pose)['plane_rms_m'] == pytest.approx(scan_std / 8)
    assert fixture(scan_count=1, scan_std=scan_std)(pose) == 'insufficient_support'
    assert fixture(scan_std=scan_std)(pose) == 'insufficient_support'
    assert fixture('rough', scan_count=64, scan_std=scan_std)(pose) == 'insufficient_support'


def test_noisy_single_scan_cell_is_excluded_from_an_otherwise_stable_plane():
    counts = np.full((20, 20), 64)
    counts[10, 10] = 1
    gate = fixture(scan_count=counts, scan_std=.010)
    result = gate.explain(gate.candidate((0., 0., .84), 0.))
    assert result['accepted']
    assert result['supported_area_m2'] == pytest.approx(.20*.16 - .02**2)


def test_compiled_combined_drop_boundary_and_shared_pose_gate():
    from _luggage_box_overlap import combined_release_drop_allowed
    assert combined_release_drop_allowed(.020, .050, .070)
    assert combined_release_drop_allowed(.020 + .5e-9, .050, .070)
    assert not combined_release_drop_allowed(.020 + 2e-9, .050, .070)
    gate = fixture()
    gate.release_gap_m = .05
    gate.cfg['max_combined_release_drop_m'] = .070
    candidate = gate.candidate((0., 0., .85), 0.)
    assert gate(candidate) == 'combined_release_drop_exceeded'
    gate.release_gap_m = .015
    detail = gate.explain(candidate)
    assert detail['accepted'] and detail['predicted_settlement_interval_m'] == pytest.approx([.025]*2)
