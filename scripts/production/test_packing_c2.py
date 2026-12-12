"""C2-OFFLINE behavioural controls for the tagged synthetic survey and C1 bridge."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
from packing_case_export import synthetic_snapshot, write_snapshot
from research.packing_newton.cases import read_case
from research.packing_newton.cases.archive import canonical, digest
from research.packing_newton.reconstruction.geometry import ROOT, check_targets, checked_hull, measure_errors
from research.packing_newton.reconstruction.survey import (
    diagnose_recording, fit_faces, reconstruct, sample_fixture,
)
from research.packing_newton.reconstruction.verify import FIXTURES


CLI = Path(__file__).with_name('packing_case_export.py')


@pytest.fixture
def manifest():
    return json.loads((FIXTURES / 'manifest.json').read_bytes())


def _survey(out, manifest, name):
    raw = out / 'survey.npz'
    gauge = out / 'gauges.json'
    transform = manifest['scene']['world_from_container']
    sample_fixture(raw, manifest['fixtures'][name], manifest['bodies'], transform, 11)
    gauges = json.loads((FIXTURES / gauge.name).read_bytes())
    gauges['measurements'] = gauges['measurements'][name]
    gauge.write_bytes(canonical(gauges))
    return raw, gauge, transform


def _read(raw, gauge, transform):
    return reconstruct(raw, gauge, transform, digest(raw.read_bytes()), digest(gauge.read_bytes()))


@pytest.mark.parametrize('name', ['F0', 'F1', 'F2', 'F3'])
def test_roundtrip_world_to_measured_bodies(tmp_path, manifest, name):
    fixture = manifest['fixtures'][name]
    raw, gauge, transform = _survey(tmp_path, manifest, name)
    fit = json.loads(canonical(_read(raw, gauge, transform)))
    assert fit['unobserved_space'] == 'unknown'
    assert len(fit['objects']) == (0 if name == 'F0' else 2)
    errors = measure_errors(fixture, manifest['bodies'], fit['objects'])
    for label, error in errors.items():
        assert error['center_m'] <= .0001 and error['max_edge_m'] <= .0001
        assert error['angle_deg'] <= .01
        obj = fit['objects'][label]
        assert obj['load_capacity'] == 'unknown'
        assert 'bottom' in obj['unknown_faces']
        assert obj['residual_p95_m'] <= .0001
        assert 'mass_kg' not in obj['rigid_body']
    if name == 'F1':
        # Assert a known WORLD corner independently of the inverse transform.
        with np.load(raw) as scan:
            xyz = scan['left/top'][0, 0]
        xyz_world, rpy = origin_in_world(load_scene_tf_config(ROOT / manifest['scene']['path']))
        world = Rotation.from_euler('xyz', rpy).apply([-.28, -.495, .78]) + xyz_world
        np.testing.assert_allclose(xyz, world, rtol=0, atol=1e-10)
    if name == 'F3':
        short = fit['objects']['short']
        assert 'minus_x' in short['unknown_faces']
        assert 'side_height' not in short['observed']
        assert short['rigid_body']['source'] == 'top_and_gauge'


def test_masked_f2_top_only_is_underdetermined_without_gauge(tmp_path, manifest):
    raw, gauge, transform = _survey(tmp_path, manifest, 'F2')
    with np.load(raw) as archive:
        top = {k: archive[k] for k in archive.files if k.endswith('/top')}
    np.savez_compressed(raw, **top)
    gauge.write_bytes(canonical(dict(measurements={}, error_bound_m=0., source='no calipers')))
    groups = _read(raw, gauge, transform)['objects']
    assert set(groups) == {'near', 'far'}
    for item in groups.values():
        assert item['status'] == 'underdetermined' and item['rigid_body'] is None
        assert item['load_capacity'] == 'unknown' and item['gauge_dimensions'] is None
        assert item['observed']['top_center_container'][2] == pytest.approx(.78)
        assert 'side_height' not in item['observed']


def test_height_follows_gauge_only_for_occluded_body(tmp_path, manifest):
    raw, gauge, transform = _survey(tmp_path, manifest, 'F3')
    gauges = json.loads(gauge.read_bytes())
    gauges['measurements']['short'][2] -= .02
    gauge.write_bytes(canonical(gauges))
    change = _read(raw, gauge, transform)['objects']['short']['rigid_body']
    assert change['center_container'][2] == pytest.approx(.65)
    gauges['measurements']['tall'][2] -= .02
    gauge.write_bytes(canonical(gauges))
    with pytest.raises(ValueError, match='C2_GAUGE_CONFLICT'):
        _read(raw, gauge, transform)


def test_noisy_or_corrupt_scan_fails_closed(tmp_path, manifest):
    raw, gauge, transform = _survey(tmp_path, manifest, 'F2')
    with np.load(raw) as scan:
        top = scan['near/top']
    top[3, 4, 2] += .02
    with pytest.raises(ValueError, match='C2_PATCH_INCONSISTENT'):
        fit_faces({'top': top}, [.55, .40, .25])
    with pytest.raises(ValueError, match='C2_SURVEY_DIGEST'):
        reconstruct(raw, gauge, transform, '0' * 64, digest(gauge.read_bytes()))


def test_independent_reference_actions_and_physics_inputs(manifest):
    hull = checked_hull(manifest)
    result = {name: check_targets(hull, name, fixture, manifest['bodies'])
              for name, fixture in manifest['fixtures'].items()}
    assert result['F1']['channel']['first']['bottom_above_floor_m'] == 0.
    bridge = result['F2']['bridge']['first']
    assert bridge['bottom_above_floor_m'] == pytest.approx(.25)
    assert bridge['support_ratio'] == pytest.approx(1.)
    assert result['F3']['open']['next']['reason'] is None
    assert result['F3']['blocked']['next']['reason'] == 'edge_occupied_overlap'
    assert result['F4']['unsupported']['first']['reason'] == 'insufficient_support'
    assert result['F5']['push']['release_velocity_container'] == pytest.approx([1.2, 0, 0])


def test_same_f3_first_action_twice_loses_fork(manifest):
    fixture = manifest['fixtures']['F3']
    first, second = fixture['actions']
    second.update(first, id='blocked')
    with pytest.raises(ValueError, match='C2_NEXT_BRANCH_MISMATCH'):
        check_targets(checked_hull(manifest), 'F3', fixture, manifest['bodies'])


def test_chamfer_and_scene_identity(manifest):
    hull = checked_hull(manifest)
    fixture = manifest['fixtures']['F1']
    fixture['old_boxes'][0]['center_container'][1] = .4
    with pytest.raises(ValueError, match='C2_OUTSIDE_HULL'):
        check_targets(hull, 'F1', fixture, manifest['bodies'])
    manifest['scene']['world_from_container']['translation'][0] = 0.
    with pytest.raises(ValueError, match='C2_SCENE_MISMATCH'):
        checked_hull(manifest)


def test_c1_unknown_map_stays_unknown(tmp_path):
    path = tmp_path / 'case'
    write_snapshot(path, synthetic_snapshot('unknown'), case_id='T', session='T', tick=0, scene={})
    case = read_case(path)
    before = case.checksums()
    report = diagnose_recording(case)
    assert report['physical_reconstruction'] == 'not_evaluated'
    assert report['rigid_bodies'] is None and report['load_capacity'] == 'unknown'
    assert report['observed']['surface_z_range_container'] is None
    assert sum(report['volume']['active_cells_by_z']['unknown']) == sum(case.active)
    assert read_case(path).checksums() == before


@pytest.mark.parametrize('file,reason', [
    ('manifest.json', 'C2_MANIFEST_DIGEST'), ('gauges.json', 'C2_GAUGE_DIGEST')])
def test_cli_rejects_tampered_inputs_before_reconstruction(tmp_path, file, reason):
    for name in ('manifest.json', 'gauges.json'):
        (tmp_path / name).write_bytes((FIXTURES / name).read_bytes())
    (tmp_path / file).write_text('{}')
    out = tmp_path / 'out'
    process = subprocess.run([sys.executable, str(CLI), 'verify', 'C2', '--manifest',
                              str(tmp_path / 'manifest.json'), '--out', str(out)], capture_output=True)
    assert process.returncode == 2 and reason in process.stderr.decode()
    assert not (out / 'F0').exists()


def test_cli_rejects_swapped_case_and_reports_missing_recording(tmp_path):
    write_snapshot(tmp_path / 'R5/case', synthetic_snapshot('free'),
                   case_id='R6', session='T', tick=0, scene={})
    out = tmp_path / 'out'
    process = subprocess.run([sys.executable, str(CLI), 'verify', 'C2', '--manifest',
                              str(FIXTURES / 'manifest.json'), '--out', str(out),
                              '--data-root', str(tmp_path)], capture_output=True)
    assert process.returncode == 2
    result = json.loads((out / 'result.json').read_bytes())
    assert not result['passed'] and result['site_status'] == 'not_evaluated'
    rows = {c['case_id']: c for c in result['cases']}
    assert rows['R5']['status'] == 'fail' and rows['R5']['reason'] == 'C2_RECORDING_IDENTITY'
    assert rows['R6']['status'] == 'not_evaluated'
    assert not list(out.glob('R*/reconstruction.json'))


def test_catalog_bodies_declare_synthetic_only_mass_properties(manifest):
    assert set(manifest['bodies']) == {'inch20', 'carryon', 'inch28'}
    for body in manifest['bodies'].values():
        size = np.asarray(body['dimensions'])
        expected = (np.dot(size, size) - size**2) * body['mass_kg'] / 12
        np.testing.assert_allclose(np.asarray(body['inertia_body']).reshape(3, 3), np.diag(expected))
        assert body['center_of_mass_body'] == [0, 0, 0]
        assert body['friction'] > 0 and body['contact_geometry'] == 'box'
        assert 'assumed' in body['source']
