"""C1 archive, native admission and read-only CLI controls."""
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from luggage_mapping.observer import assemble_snapshot
from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
from luggage_planning.placement_prior.task_slots import observed_placement_slots
from test_joint_operation_observer import columns_for, configuration, identity, snapshot
from test_canonical_cargo_geometry import authority
from packing_case_export import (
    _capture_admission, _inspect, read_snapshot, synthetic_snapshot, write_snapshot,
)
from research.packing_newton.cases import read_case
from research.packing_newton.cases.archive import canonical, digest
from research.packing_newton.cases.fixtures import DIMENSIONS
from research.packing_newton.cases.physical import read_physical_scene, write_physical_scene


CLI = Path(__file__).with_name('packing_case_export.py')
BASE = dict(case_id='T1', session='offline-1', tick=3, scene={'fixture': 'T'})


@pytest.mark.parametrize('name,expected', [
    ('flat', (True, True)), ('below', (True, True)), ('above', (True, False)),
    ('free', (True, False)), ('unknown', (False, False)),
])
def test_t_native_roundtrip_and_placement(tmp_path, name, expected):
    original = synthetic_snapshot(name)
    path = tmp_path / 'case'
    write_snapshot(path, original, **BASE)
    archived = read_case(path)
    current = read_snapshot(path)
    assert current == original
    assert archived.metadata['source'] == asdict(original.source)
    assert not current.volume.cargo_geometry_json
    assert current.volume.origin_container == (-.4, -.4, .53)
    descriptor = json.loads(original.surface.confirmation_json)['geometry_descriptor']
    assert archived.metadata['scene_sha256'] == digest(canonical(dict(fixture='T', geometry_descriptor=descriptor)))
    grid = archived.arrays()['states']
    assert grid.shape == (50, 40, 40)
    expected_grid = np.ones_like(grid)
    if name in ('flat', 'below', 'above'):
        expected_grid[:10, 12:28, 12:28] = 2
    if name == 'below':
        expected_grid[:9, 12:28, 12:28] = 0
    if name == 'above':
        expected_grid[11, 12:28, 12:28] = 0
    if name == 'unknown':
        expected_grid.fill(0)
    np.testing.assert_array_equal(grid, expected_grid)
    assert not grid.flags.writeable
    actual = []
    for mode in ('floor', 'stack'):
        slots, _ = observed_placement_slots(current.surface, current.volume, DIMENSIONS, mode,
            limits=load_attachment_geometry_policy(), margin=.02, vertical_margin=0.)
        actual.append(bool(slots))
    assert tuple(actual) == expected


def test_historical_descriptor_and_inactive_cell(tmp_path):
    config, _, _ = configuration(tmp_path, size=(.4, .6, 1.48), floor=.53, resolution=.02)
    states = [1] * math.prod(config.dimensions_xyz)
    states[-1] = 3
    original = snapshot(config, states)
    write_snapshot(tmp_path / 'case', original, **BASE)
    captured = read_snapshot(tmp_path / 'case')
    assert captured == original
    assert captured.surface.record()['ceiling_z_container'] == pytest.approx(2.01)
    assert not captured.volume.active[-1] and captured.volume.states[-1] == 0
    assert json.loads(captured.surface.confirmation_json)['inner_size'][2] == pytest.approx(1.48)


def test_keep_cargo_sensor_provenance_and_request_bytes(tmp_path):
    from luggage_msgs.srv import PrepareJointOperationV2
    from rclpy.serialization import serialize_message
    config, _, _ = configuration(tmp_path)
    states = [1] * math.prod(config.dimensions_xyz)
    columns = columns_for(config, states)
    states[0] = 2
    cargo = replace(authority(), nominal_translation=(0., 0., .7))
    original = assemble_snapshot(config, identity(config), 2, columns, states,
        scene_revision='scene', request_id='req', evidence_sources=[5] + [1] * (len(states)-1),
        cargo_geometry_json=(json.dumps(cargo.record()),), cargo_sensor_free_indices=(0,))
    request = PrepareJointOperationV2.Request(expected_map_epoch=original.source.epoch,
        expected_map_revision=original.source.map_revision, geometry_hash=original.source.geometry_hash)
    inputs = dict(robot_state={'stamp_ns': 7}, budget={'candidate_limit': 4},
                  measurement={'id': 'incoming'}, configuration={'method': 'legacy'},
                  versions={'core': 'v1'}, suction_domain=None)
    case = tmp_path / 'case'
    request_bytes = serialize_message(request)
    write_snapshot(case, original, **BASE, **inputs, prepare_request_cdr=request_bytes)
    assert read_snapshot(case) == original
    assert read_case(case).prepare_request_cdr == request_bytes
    assert read_case(case).metadata['inputs'] == inputs
    assert _inspect(case)['prepare'] == 'not_evaluated'
    request.expected_map_epoch = '999'
    with pytest.raises(ValueError, match='CASE_PREPARE_MAP_MISMATCH'):
        write_snapshot(tmp_path / 'mixed', original, **BASE, prepare_request_cdr=serialize_message(request))


@pytest.mark.parametrize('control,reason', [
    ('version', 'CASE_VERSION_MISMATCH'), ('checksum', 'CASE_CHECKSUM_MISMATCH'),
    ('origin', 'CASE_COORDINATE_MISMATCH'), ('epoch', 'CASE_SOURCE_MISMATCH'),
])
def test_refuse_damaged_or_incoherent_input(tmp_path, control, reason):
    case = tmp_path / 'case'
    original = synthetic_snapshot('flat')
    write_snapshot(case, original, **BASE)
    if control == 'checksum':
        raw = (case / 'map.npz').read_bytes()
        (case / 'map.npz').write_bytes(raw[:-1])
    else:
        path = case / 'manifest.json'
        body = json.loads(path.read_bytes())
        del body['sha256']
        header = body['header']
        if control == 'version':
            header['schema'] = 'packing_case_v0'
        elif control == 'origin':
            header['volume']['origin_container'][2] = 0.
        else:
            header['epoch'] = header['source']['epoch'] = '2'
        path.write_bytes(canonical(dict(body, sha256=digest(canonical(body)))))
    with pytest.raises(ValueError, match=reason):
        read_snapshot(case)


def test_admission_for_other_map_refused_before_publication(tmp_path):
    world, reference, _ = _capture_admission(tmp_path, synthetic_snapshot('flat'))
    params = dict(BASE, scene={'world_from_container': world})
    with pytest.raises(ValueError, match='CASE_ADMISSION_MAP_MISMATCH'):
        write_snapshot(tmp_path / 'mixed', synthetic_snapshot('above'), admission=reference, **params)
    assert not (tmp_path / 'mixed').exists()


def test_separate_physics_does_not_change_policy_inputs(tmp_path):
    case, other, physics = tmp_path / 'case', tmp_path / 'other', tmp_path / 'physics.json'
    write_snapshot(case, synthetic_snapshot('flat'), **BASE)
    write_snapshot(other, synthetic_snapshot('above'), **BASE)
    before = read_case(case)
    body = dict(id='rigid-1', source='fixture', dimensions=[.32, .32, .2],
                center_container=[0., 0., .63], quaternion_xyzw_container=[0., 0., 0., 1.],
                center_of_mass_body=[0., 0., 0.], inertia_body=np.eye(3).ravel().tolist(),
                contact_geometry='box', mass_kg=1., friction=.4)
    write_physical_scene(physics, before, source='assumption', objects=[body])
    assert read_physical_scene(physics, before)['objects'] == [body]
    assert _inspect(case, physics)['stage'] == 'physical_reconstruction'
    assert _inspect(case)['stage'] == 'map_diagnostics'
    assert read_case(case) == before
    with pytest.raises(ValueError, match='PHYSICAL_SCENE_BINDING_MISMATCH'):
        read_physical_scene(physics, read_case(other))
    with pytest.raises(ValueError, match='PHYSICAL_SCENE_INCOMPLETE_BODY'):
        write_physical_scene(tmp_path / 'incomplete', before, source='test', objects=[dict(body, mass_kg=0)])


def test_cli_fresh_process_and_admission_parity(tmp_path):
    manifest = tmp_path / 'input.json'
    out = tmp_path / 'run'
    manifest.write_text(json.dumps(dict(schema='packing_case_export_v1', cases=[
        dict(kind='admission', case_id='T-admission', session='T', tick=0)])))
    command = [sys.executable, str(CLI), 'verify', 'C1', '--manifest', str(manifest), '--out', str(out)]
    subprocess.run(command, check=True, capture_output=True)
    result = json.loads((out / 'result.json').read_text())
    assert result['coverage'] == {'R5': 'not_evaluated', 'R6': 'not_evaluated', 'T-admission': 'pass'}
    case, = result['cases']
    assert case['stage'] == 'decision_replay' and case['changed_fields'] == []
    assert case['prepare'] == 'not_evaluated' and 'suction_domain' in case['missing']
    assert case['expected'] == {'accepted': False, 'reason': 'edge_occupied_overlap'}
    assert case['replay']['parity'] is True
    assert subprocess.run(command, capture_output=True).returncode != 0
