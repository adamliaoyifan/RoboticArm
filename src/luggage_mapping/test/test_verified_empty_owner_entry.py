"""Official owner entry controls use synthetic inputs, not deployment authority."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import pytest
import yaml
from test_structure_owner_entry import inputs
from luggage_mapping.observer import ObserverConfiguration
from luggage_mapping.verified_empty import VerifiedEmptyRegion


def test_partial_verification_through_real_owner_cli(inputs,tmp_path):
    geometry,config_file,structure,config=inputs
    config.update(scene_revision='fixture-scene',calibration_sha256='b'*64)
    config_file.write_text(yaml.safe_dump(config))
    projection=json.loads(structure.read_text())
    record=VerifiedEmptyRegion.from_record(dict(schema='verified_empty_region_v1',frame_id='container_link',length_unit='m',
        verification_id='synthetic-survey',container_instance_id='synthetic-only',
        geometry_hash=projection['geometry_hash'],structure_model_sha256=projection['model_sha256'],
        scene_revision='fixture-scene',calibration_sha256='b'*64,source_sha256='c'*64,
        verified_by='test-only',source_kind='survey',clock_domain='ros',acquired_stamp_ns=100,
        expires_stamp_ns=1000,begin_container=[-.5,-.5,0.],end_container=[.5,.5,1.],uncertainty_m=0.))
    commands=[dict(op='integrate',sensor_id='lidar',observation_id='ray',optical_frame='lidar',clock_domain='ros',
        geometry_hash=projection['geometry_hash'],epoch=1,stamp_ns=100,lidar_xyz=True,
        transform=dict(translation=[-.45,-.05,.45],rotation=[1,0,0,0,1,0,0,0,1],stamp_ns=100),points_m=[[.9,0,0]]),
        dict(op='verify_empty',expected_epoch=1,now_ns=200,verification=record.record()),
        dict(op='acquire',now_ns=200),dict(op='cells',begin=[4,4,4],end=[6,6,6]),dict(op='surface'),
        dict(op='invalidate_verified_empty',expected_epoch=1,reason='disturbance'),
        dict(op='acquire',now_ns=201),dict(op='cells',begin=[5,5,5],end=[6,6,6])]
    request=tmp_path/'verification.yaml';request.write_text(yaml.safe_dump(commands))
    output=tmp_path/'result.yaml'
    result=subprocess.run([os.environ['OBSERVER_CORE_CLI'],'--geometry',str(geometry),'--config',str(config_file),
        '--commands',str(request),'--out',str(output)],capture_output=True,text=True,timeout=10)
    assert result.returncode==0,result.stderr
    rows=yaml.safe_load(output.read_text())
    assert rows[1]['identity']['verified_empty_sha256']
    assert rows[2]['identity']['config_digest']==ObserverConfiguration.load(geometry,config_file).config_digest
    assert rows[2]['identity']['observed_revision']==1
    assert {c['evidence_source'] for c in rows[3]['data']['cells']}=={'sensor','verified_empty','structure'}
    assert not next(c for c in rows[4]['data'] if c['x']==c['y']==4)['has_occupied']
    assert not rows[6]['identity']['verified_empty_sha256']
    assert rows[7]['data']['cells'][0]['state']=='unknown'
