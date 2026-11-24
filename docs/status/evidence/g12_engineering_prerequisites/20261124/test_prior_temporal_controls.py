"""Frozen synthetic-time control through the installed official native CLI."""
import hashlib
import json
import os
import subprocess

import yaml
from test_structure_owner_entry import inputs


def test_expiry_then_clock_rollback_cannot_revive_old_verification(inputs, tmp_path):
    geometry, configuration, structure, config = inputs
    config.update(scene_revision='fixture-scene', calibration_sha256='b'*64)
    configuration.write_text(yaml.safe_dump(config))
    projection = json.loads(structure.read_text())
    record = dict(schema='verified_empty_region_v1', frame_id='container_link', length_unit='m',
        verification_id='clock-control', container_instance_id='synthetic-only',
        geometry_hash=projection['geometry_hash'], structure_model_sha256=projection['model_sha256'],
        scene_revision='fixture-scene', calibration_sha256='b'*64, source_sha256='c'*64,
        verified_by='synthetic-surveyor', source_kind='survey', clock_domain='ros',
        acquired_stamp_ns=100, expires_stamp_ns=1000, begin_container=[-.5,-.5,0.],
        end_container=[.5,.5,1.], uncertainty_m=0.)
    commands = [dict(op='integrate', sensor_id='lidar', observation_id='ray', optical_frame='lidar',
        clock_domain='ros', geometry_hash=projection['geometry_hash'], epoch=1, stamp_ns=100,
        lidar_xyz=True, points_m=[[.9,0,0]], transform=dict(translation=[-.45,-.05,.45],
            rotation=[1,0,0,0,1,0,0,0,1], stamp_ns=100)),
        dict(op='verify_empty', expected_epoch=1, now_ns=200, verification=record),
        dict(op='acquire', now_ns=1000),
        dict(op='verify_empty', expected_epoch=1, now_ns=300, verification=record,
             expect_status='VERIFICATION_NO_LONGER_ACTIVE'),
        dict(op='acquire', now_ns=300), dict(op='cells', begin=[5,5,5], end=[6,6,6])]
    request, response = tmp_path/'requests.yaml', tmp_path/'responses.yaml'
    request.write_text(yaml.safe_dump(commands))
    result = subprocess.run([os.environ['OBSERVER_CORE_CLI'], '--geometry', str(geometry),
        '--config', str(configuration), '--commands', str(request), '--out', str(response)],
        capture_output=True, text=True, timeout=20)
    (tmp_path/'cli.json').write_text(json.dumps(dict(exit_code=result.returncode,
        stdout=result.stdout, stderr=result.stderr), indent=2))
    assert result.returncode == 0, result.stderr
    rows = yaml.safe_load(response.read_text())
    assert rows[1]['identity']['verified_empty_sha256']
    assert rows[3]['status'] == 'VERIFICATION_NO_LONGER_ACTIVE'
    assert not rows[4]['identity']['verified_empty_sha256']
    assert rows[5]['data']['cells'][0]['state'] == 'unknown'
