"""Inventory CLI controls with constructed typed inputs, never run evidence."""
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest


def source(tmp_path):
    from luggage_msgs.msg import SuctionTopDomainV2
    from luggage_msgs.srv import PrepareJointOperationV2,RetainSuctionObservationV2
    from moveit_msgs.srv import GetPlanningScene
    from uld_occ_observer.srv import GetSnapshot,ReadSurface,ReadCells
    from rclpy.serialization import serialize_message

    run=tmp_path/'constructed';prepare=run/'runtime/prepare';prepare.mkdir(parents=True)
    urdf=b'<robot name="fixture"><link name="world"/></robot>';srdf=b'<robot name="fixture"/>'
    (run/'runtime/robot.urdf').write_bytes(urdf);(run/'runtime/robot.srdf').write_bytes(srdf)
    config=run/'config.yaml';config.write_text('constructed: true\n')
    launch=dict(model_sha256=hashlib.sha256(urdf+srdf).hexdigest(),
        resolved=dict(scene_tf_config=str(config)),map_owner=dict(geometry_file=str(config),config_file=str(config)),
        operation_atlas=dict(parameters=dict(atlas_mode='disabled')))
    (run/'runtime/launch.json').write_text(json.dumps(launch))
    request=PrepareJointOperationV2.Request(request_id='constructed-request',generation=2,budget_s=1200.)
    request.detection.id='detected_box';request.detection.header.stamp.nanosec=7
    domain=SuctionTopDomainV2(box_id='detected_box',instance_id='physical_instance',generation=2)
    records=[('prepare_request',request),('domain_admission_input',domain),
        ('observation_retain_response',RetainSuctionObservationV2.Response()),
        ('observer_get_snapshot_response',GetSnapshot.Response()),
        ('observer_read_surface_response',ReadSurface.Response()),
        ('observer_read_cells_response',ReadCells.Response()),('scene_response',GetPlanningScene.Response()),
        ('prepare_response',PrepareJointOperationV2.Response(success=False,reason='CONSTRUCTED'))]
    rows=[]
    for index,(boundary,value) in enumerate(records):
        raw=serialize_message(value);data=gzip.compress(raw,mtime=0);name=f'{index}.cdr.gz';(prepare/name).write_bytes(data)
        rows.append(dict(file=name,boundary=boundary,bytes=len(raw),encoding='gzip',stored_bytes=len(data),
            sha256=hashlib.sha256(raw).hexdigest(),stored_sha256=hashlib.sha256(data).hexdigest(),monotonic_ns=index))
    (prepare/'boundaries.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    case=run/'suction_inputs/case-000';case.mkdir(parents=True)
    (case/'record.json').write_text(json.dumps(dict(identity=['physical_instance',2],stamp_ns=7)))
    (case/'inputs.npz').write_bytes(b'constructed inventory bytes; not usable sampling data')
    return run


def invoke(tmp_path,run):
    output=tmp_path/'frozen'
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('preparation_replay_inputs.py')),
        '--run',str(run),'--evidence',str(output)],capture_output=True,text=True)
    (tmp_path/'stdout.log').write_text(result.stdout);(tmp_path/'stderr.log').write_text(result.stderr)
    return result,json.loads((output/'manifest.json').read_text())


def test_inventory_keeps_detection_and_physical_instance_distinct(tmp_path):
    run=source(tmp_path);result,report=invoke(tmp_path,run)
    assert result.returncode==0 and report['capture_complete']
    case=report['cases'][0]
    assert (case['box_id'],case['instance_id'])==('detected_box','physical_instance')
    assert not case['original_success'] and case['original_reason']=='CONSTRUCTED'
    assert 'live' in report['scope']


@pytest.mark.parametrize('defect,reason',[
    ('samples','MISSING_EXACT_MEASURED_SUCTION_CAPTURE'),
    ('boundary','MISSING_PREPARATION_BOUNDARY'),('bytes','STORED_BOUNDARY_HASH_MISMATCH')])
def test_missing_or_corrupt_evidence_is_refused_by_real_cli(tmp_path,defect,reason):
    run=source(tmp_path)
    if defect=='samples':(run/'suction_inputs/case-000/record.json').unlink()
    elif defect=='boundary':
        journal=run/'runtime/prepare/boundaries.jsonl'
        rows=[json.loads(line) for line in journal.read_text().splitlines()]
        journal.write_text(''.join(json.dumps(row)+'\n' for row in rows if row['boundary']!='scene_response'))
    else:(run/'runtime/prepare/0.cdr.gz').write_bytes(b'broken')
    result,report=invoke(tmp_path,run)
    assert result.returncode==1 and not report['capture_complete']
    assert any(reason in error for error in report['errors'])
