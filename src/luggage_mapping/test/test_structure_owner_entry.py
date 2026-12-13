"""Configuration-to-owner controls, with a synthetic deployment-source fixture.

Set OBSERVER_CORE_CLI to the newly built native executable. This control checks
the official CLI's exit/status and actual cells, not source-code spelling.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess

import pytest
import yaml

from luggage_description.container_geometry import normalize_descriptor
from luggage_description.container_structure import ContainerStructure, canonical_json, project_structure
from luggage_mapping.observer import ObserverConfiguration


@pytest.fixture
def inputs(tmp_path):
    descriptor = normalize_descriptor(dict(schema_version=1, frame_id='container_link',
        length=1., width=1., floor_z=0., ceiling_z=1.)).descriptor()
    canonical = canonical_json(descriptor)
    geometry = tmp_path/'geometry.yaml'
    geometry.write_text(yaml.safe_dump(dict(schema='uld_geometry_export_v1',
        descriptor_json=canonical, descriptor_sha256=hashlib.sha256(canonical.encode()).hexdigest())))
    model = ContainerStructure.from_record(dict(schema='uld_structure_v1', frame_id='container_link',
        length_unit='m', container_instance_id='synthetic-only', geometry_hash=descriptor['geometry_hash'],
        source_kind='metrology', source_sha256=hashlib.sha256(b'synthetic control').hexdigest(),
        boxes=[dict(name='rib', center_container=[-.05, -.05, .45], dimensions=[.02]*3,
                    quaternion_xyzw=[0,0,0,1], uncertainty_m=0.)]))
    projection = project_structure(model, descriptor, .1)
    structure = tmp_path/'structure.json'
    structure.write_text(canonical_json(projection)+'\n')
    config = dict(resolution_m=.1, depth_z_min_m=.01, depth_z_max_m=6., clock_domain='ros',
                  structure_file=structure.name, structure_sha256=hashlib.sha256(structure.read_bytes()).hexdigest())
    config_path = tmp_path/'config.yaml'
    config_path.write_text(yaml.safe_dump(config))
    return geometry, config_path, structure, config


def _run(tmp_path, geometry, config):
    executable = os.environ.get('OBSERVER_CORE_CLI')
    if not executable or not Path(executable).is_file():
        pytest.fail('newly built OBSERVER_CORE_CLI is required; no skipped owner controls')
    descriptor = json.loads(yaml.safe_load(geometry.read_text())['descriptor_json'])
    commands = tmp_path/'commands.yaml'
    commands.write_text(yaml.safe_dump([
        dict(op='integrate', sensor_id='lidar', observation_id='ray', optical_frame='lidar',
             clock_domain='ros', geometry_hash=descriptor['geometry_hash'], epoch=1, stamp_ns=100,
             lidar_xyz=True, points_m=[[.9,0,0]],
             transform=dict(rotation=[1,0,0,0,1,0,0,0,1], translation=[-.45,-.05,.45], stamp_ns=100)),
        dict(op='acquire', now_ns=100),
        dict(op='cells', begin=[4,4,4], end=[5,5,5]),
        dict(op='surface'),
    ]))
    output = tmp_path/'response.yaml'
    result = subprocess.run([executable, '--geometry', str(geometry), '--config', str(config),
        '--commands', str(commands), '--out', str(output)], capture_output=True, text=True, timeout=10)
    return result, yaml.safe_load(output.read_text()) if output.exists() else None


def test_real_owner_preserves_structure_and_adapter_digest(inputs, tmp_path):
    geometry, config_path, _, _ = inputs
    adapter = ObserverConfiguration.load(geometry, config_path)
    result, rows = _run(tmp_path, geometry, config_path)
    assert result.returncode == 0, result.stderr
    assert rows[0]['status'] == 'INTEGRATED'
    assert rows[1]['identity']['config_digest'] == adapter.config_digest
    assert rows[1]['identity']['observed_revision'] == 1
    assert rows[2]['data']['cells'][0]['state'] == 'occupied'
    assert rows[2]['data']['cells'][0]['evidence_source'] == 'structure'
    column = next(c for c in rows[3]['data'] if c['x'] == c['y'] == 4)
    assert not column['has_occupied']  # Structural rib is not a cargo support.


@pytest.mark.parametrize('mutation', ['corrupt', 'wrong_resolution', 'missing_file', 'unknown_source'])
def test_owner_and_adapter_refuse_bad_structure(inputs, tmp_path, mutation):
    geometry, config_path, structure, config = inputs
    if mutation == 'corrupt':
        structure.write_text(structure.read_text()+' ')
    elif mutation == 'missing_file':
        structure.unlink()
    else:
        projection = json.loads(structure.read_text())
        if mutation == 'wrong_resolution': projection['resolution_m'] = .2
        else:
            model = json.loads(projection['model_json'])
            model['source_kind'] = 'gazebo'
            projection['model_json'] = canonical_json(model)
            projection['model_sha256'] = hashlib.sha256(projection['model_json'].encode()).hexdigest()
        structure.write_text(canonical_json(projection))
        config['structure_sha256'] = hashlib.sha256(structure.read_bytes()).hexdigest()
        config_path.write_text(yaml.safe_dump(config))
    with pytest.raises((ValueError, FileNotFoundError)):
        ObserverConfiguration.load(geometry, config_path)
    result, _ = _run(tmp_path, geometry, config_path)
    assert result.returncode != 0
    expected = dict(corrupt='STRUCTURE_ARTIFACT_CORRUPT', wrong_resolution='STRUCTURE_IDENTITY_MISMATCH',
                    missing_file='CONFIG_FILE_UNAVAILABLE', unknown_source='UNSUPPORTED_STRUCTURE_SOURCE')
    assert expected[mutation] in result.stderr


@pytest.mark.parametrize('margin', [-.01, True, float('inf'), float('nan'), None])
def test_reject_invalid_lidar_pullback(inputs, margin):
    geometry, config_path, _, config = inputs
    config_path.write_text(yaml.safe_dump(dict(config, lidar_free_ray_pullback_m=margin)))
    with pytest.raises(ValueError, match='INVALID_FREE_RAY_PULLBACK'):
        ObserverConfiguration.load(geometry, config_path)


def test_lidar_pullback_binds_owner_and_adapter(inputs, tmp_path):
    geometry, config_path, _, config = inputs
    baseline = ObserverConfiguration.load(geometry, config_path)
    config_path.write_text(yaml.safe_dump(dict(config, lidar_free_ray_pullback_m=.08)))
    adapter = ObserverConfiguration.load(geometry, config_path)
    assert adapter.config_digest != baseline.config_digest
    result, rows = _run(tmp_path, geometry, config_path)
    assert result.returncode == 0, result.stderr
    assert rows[1]['identity']['config_digest'] == adapter.config_digest
