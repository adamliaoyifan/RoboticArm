"""Replay complete and damaged historical reference captures without a simulator."""
import gzip
import hashlib
import json

import pytest

from historical_reference import audit_reference


RAW=b'pose { name: "fixture" id: 1 position { z: 1 } }\n'


def reference_run(folder):
    root=folder/'reference';root.mkdir(parents=True)
    digest='a'*64;operation='100_'+digest[:16]
    (folder/'runtime/execution'/operation).mkdir(parents=True)
    (folder/'driver').mkdir()
    (folder/'driver/manifest.json').write_text(json.dumps(dict(completed_boxes=[dict(index=1,plan_digest=digest)])))
    (folder/'manifest.json').write_text(json.dumps(dict(stages=[dict(stage='driver',begin=100.,elapsed_s=20.)])))
    samples=[]
    for i,t in enumerate([99,109,119]):
        name=f'{i}_pose.txt.gz';(root/name).write_bytes(gzip.compress(RAW))
        samples.append(dict(file=name,phase=operation+':COMPLETE:5',exit_code=0,
            bytes=len(RAW),sha256=hashlib.sha256(RAW).hexdigest(),started_monotonic_ns=int(t*1e9)))
    (root/'tail.txt.gz').write_bytes(gzip.compress(RAW))
    tail=dict(file='tail.txt.gz',bytes=len(RAW),sha256=hashlib.sha256(RAW).hexdigest())
    v=dict(tail_record=tail,schema='reference-capture-v2',finished=True,requested_stop=True,error='',
        capture_complete=True,messages=1,pairs=[],pose_samples=samples,
        started_monotonic_ns=int(98e9),updated_monotonic_ns=int(121e9))
    (root/'summary.json').write_text(json.dumps(v))
    return v


@pytest.mark.parametrize('damage,reason', [
    ('healthy', None), ('observation', None), ('initialization', None), ('entry_survey', None),
    ('entry_survey_ik', None),
    ('entry_survey_spawn', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('entry_survey_product', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('entry_survey_hold', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('entry_survey_execute_record', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('observation_execute', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('execute_goal', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('execution_directory', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('execute_stage', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('completed', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('driver_incomplete', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('driver_missing', 'REFERENCE_AUDIT_INPUT'),
    ('driver_records_missing', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('pose_missing', 'REFERENCE_RAW_MISSING_OR_INVALID'),
    ('pose_changed', 'REFERENCE_RAW_IDENTITY'),
    ('cadence', 'REFERENCE_POSE_CADENCE_GAP'),
    ('short', 'REFERENCE_OWNER_INTERVAL_SHORT'),
    ('owner_stop', 'REFERENCE_OWNER_STOP_MISSING'),
    ('capture_error', 'REFERENCE_CAPTURE_ERROR'),
    ('counter', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('bool_counter', 'REFERENCE_CONTACT_STREAM_EMPTY'),
    ('tail_missing', 'REFERENCE_RAW_MISSING_OR_INVALID'),
    ('tail_empty_gzip', 'REFERENCE_RAW_MISSING_OR_INVALID'),
    ('tail_changed', 'REFERENCE_RAW_IDENTITY'),
    ('tail_wrong_sha', 'REFERENCE_RAW_IDENTITY'),
    ('tail_wrong_size', 'REFERENCE_RAW_IDENTITY'),
    ('unexpected_exit', 'REFERENCE_PROCESS_EXIT'),
])
def test_official_audit_applies_contact_minimum_only_after_execution(tmp_path, damage, reason):
    run=tmp_path/'run';value=reference_run(run);root=run/'reference'
    for directory in (run/'runtime/execution').iterdir():directory.rmdir()
    driver=dict(capture_complete=True, outcome='INCOMPLETE', completed_boxes=[], records=[],
        stages=[dict(stage='box1_prepare',outcome='refused',reason='PREPARE:SEARCH_INCOMPLETE')])
    value.update(capture_complete=False,messages=0,received_bytes=0)
    value['tail_record'].update(bytes=0,sha256=hashlib.sha256(b'').hexdigest())
    (root/'tail.txt.gz').write_bytes(gzip.compress(b''))
    if damage.startswith('entry_survey'):
        driver.update(outcome='ENTRY_SURVEY_COMPLETE', product='not_evaluated',
                      stages=[dict(stage='entry_survey', outcome='pass')])
        if damage == 'entry_survey_ik':
            driver['stages'].append(dict(stage='entry_survey_view', outcome='refused',
                                        reason='INITIAL_OBSERVATION_IK_REFUSED:-31'))
        elif damage == 'entry_survey_spawn':
            driver['stages'].append(dict(stage='spawn', outcome='pass'))
        elif damage == 'entry_survey_product':
            driver['product'] = 'evaluated'
        elif damage == 'entry_survey_hold':
            driver['stages'].append(dict(stage='failure_stationary_capture', outcome='pass'))
        elif damage == 'entry_survey_execute_record':
            driver['records'].append(dict(file='000_execute_goal.cdr'))
    if damage in ('observation','observation_execute','initialization'):
        driver['stages']=[dict(stage='map_initialization' if damage=='initialization' else
            'qualify_initial_observation',outcome='refused',reason='INSUFFICIENT_OBSERVATION')]
        if damage=='observation_execute':driver['stages'].append(dict(stage='execute',outcome='running'))
    if damage=='execute_goal':driver['records'].append(dict(file='000_execute_goal.cdr'))
    elif damage=='execution_directory':(run/'runtime/execution/started').mkdir()
    elif damage=='execute_stage':driver['stages'].append(dict(stage='box1_execute',outcome='running'))
    elif damage=='completed':driver['completed_boxes']=[dict(index=1,plan_digest='a'*64)]
    elif damage=='driver_incomplete':driver['capture_complete']=False
    elif damage=='driver_records_missing':del driver['records']
    elif damage=='pose_missing':(root/'0_pose.txt.gz').unlink()
    elif damage=='pose_changed':(root/'0_pose.txt.gz').write_bytes(gzip.compress(b'changed'))
    elif damage=='cadence':value['pose_samples']=value['pose_samples'][:1]
    elif damage=='short':value['updated_monotonic_ns']=int(110e9)
    elif damage=='owner_stop':value['requested_stop']=False
    elif damage=='capture_error':value['error']='RuntimeError:CONTACT_STREAM_EXIT'
    elif damage=='counter':value['received_bytes']=1
    elif damage=='bool_counter':value['messages']=False
    elif damage=='tail_missing':(root/'tail.txt.gz').unlink()
    elif damage=='tail_empty_gzip':(root/'tail.txt.gz').write_bytes(b'')
    elif damage=='tail_changed':(root/'tail.txt.gz').write_bytes(gzip.compress(b'changed'))
    elif damage=='tail_wrong_sha':value['tail_record']['sha256']='0'*64
    elif damage=='tail_wrong_size':value['tail_record']['bytes']=1
    (run/'driver/manifest.json').write_text(json.dumps(driver))
    if damage=='driver_missing':(run/'driver/manifest.json').unlink()
    (root/'summary.json').write_text(json.dumps(value))
    report=audit_reference(run, 2 if damage=='unexpected_exit' else 1)
    healthy=damage in ('healthy','observation','initialization','entry_survey','entry_survey_ik')
    assert report["complete"] is healthy
    assert report['verdict']==('PASS' if healthy else 'INCOMPLETE')
    if damage not in ('pose_changed','tail_changed','tail_wrong_sha','tail_wrong_size'):
        assert not any(item.startswith('REFERENCE_RAW_IDENTITY:') for item in report['reasons'])
    if damage in ('driver_incomplete','execute_goal','execute_stage','execution_directory'):
        assert 'REFERENCE_RAW_EMPTY:tail.txt.gz' in report['reasons']
    if reason:assert any(reason in item for item in report['reasons'])
    else:
        assert report['contact_evidence']==dict(status='not_evaluated',
            reason='execution_stage_not_reached',minimum_messages=1,
            observed_messages=0,proves_collision_freedom=False)
        assert report['process_exit_code']==1 and report['reported_capture_complete'] is False


@pytest.mark.parametrize('damage,reason',[
    ('healthy',None),('exit','REFERENCE_PROCESS_EXIT'),('deadline','REFERENCE_CAPTURE_ERROR'),
    ('early','REFERENCE_OWNER_STOP_MISSING'),('missing','REFERENCE_RAW_MISSING_OR_INVALID'),
    ('modified','REFERENCE_RAW_IDENTITY'),('join','REFERENCE_COMPLETED_BOX_POSE_MISSING'),
    ('pre_release','REFERENCE_COMPLETED_BOX_POSE_MISSING'),
    ('short','REFERENCE_OWNER_INTERVAL_SHORT'),('cadence','REFERENCE_POSE_CADENCE_GAP'),
    ('empty','REFERENCE_CONTACT_STREAM_EMPTY')])
def test_official_reference_audit_refuses_each_missing_obligation(tmp_path,damage,reason):
    run=tmp_path/'run';v=reference_run(run);root=run/'reference'
    if damage=='deadline':v['error']='RuntimeError:REFERENCE_DEADLINE_EXCEEDED'
    elif damage=='early':v['requested_stop']=False
    elif damage=='missing':(root/'0_pose.txt.gz').unlink()
    elif damage=='modified':(root/'0_pose.txt.gz').write_bytes(gzip.compress(b'changed'))
    elif damage=='join':
        for r in v['pose_samples']:r['phase']=r['phase'].replace(':5',':4')
    elif damage=='pre_release':
        for r in v['pose_samples']:r['phase']=r['phase'].replace(':COMPLETE:',':WAIT_RELEASE:')
    elif damage=='short':v['updated_monotonic_ns']=int(110e9)
    elif damage=='cadence':v['pose_samples']=v['pose_samples'][:1]
    elif damage=='empty':v['messages']=0
    (root/'summary.json').write_text(json.dumps(v))
    report=audit_reference(run, 1 if damage=='exit' else 0)
    assert report['complete'] == (damage=='healthy')
    assert report['verdict']==('PASS' if damage=='healthy' else 'INCOMPLETE')
    if reason:assert any(reason in s for s in report['reasons'])


FRAME='header { stamp { sec: 7 } }\npose { name: "box" id: 1 position { z: 1 } orientation { w: 1 } }\n\n'


def persistent_reference_run(folder, damage='healthy'):
    """Hash-bound original-frame fixtures for the historical reader."""
    value=reference_run(folder);root=folder/'reference'
    stream=dict(command=['ign','topic','-e','-t','/world/airport_loading/pose/info'],
                pid=123,exit_code=-15,worker_joined=True,error='',messages=3)
    value['pose_stream']=stream
    for index,row in enumerate(value['pose_samples']):
        raw=FRAME.encode()
        if damage=='malformed' and index==1:raw=b'header { stamp { sec: 7 } }\npose { name: "bad" }\n\n'
        (root/row['file']).write_bytes(gzip.compress(raw))
        row.update(transport='persistent_pose_stream',stream_pid=123,stream_sequence=index+1,
                   sample_complete=True,exit_code=None,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
    for name,raw in [('pose_stderr.txt.gz',b''),('pose_partial_tail.txt.gz',b''),
                     ('pose_latest_frame.txt.gz',FRAME.encode())]:
        (root/name).write_bytes(gzip.compress(raw))
        stream[name]=dict(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
    if damage=='crash':stream['exit_code']=-11
    if damage=='pid':value['pose_samples'][1]['stream_pid']=456
    if damage=='sequence':value['pose_samples'][1]['stream_sequence']=1
    if damage=='incomplete':value['pose_samples'][1]['sample_complete']=False
    if damage=='diagnostic':(root/'pose_stderr.txt.gz').unlink()
    if damage=='legacy_crash':
        row=value['pose_samples'][1];row.pop('transport');row['exit_code']=-11
    (root/'summary.json').write_text(json.dumps(value))
    return value


@pytest.mark.parametrize('damage,reason',[
    ('healthy',None),('crash','REFERENCE_POSE_STREAM_OWNERSHIP'),
    ('pid','REFERENCE_POSE_STREAM_SAMPLE_IDENTITY'),('sequence','REFERENCE_POSE_STREAM_SAMPLE_IDENTITY'),
    ('incomplete','REFERENCE_POSE_STREAM_SAMPLE_IDENTITY'),('diagnostic','REFERENCE_RAW_MISSING_OR_INVALID'),
    ('malformed','REFERENCE_POSE_FRAME_INVALID'),('legacy_crash','REFERENCE_POSE_READ_FAILED')])
def test_persistent_reference_audit(tmp_path,damage,reason):
    folder=tmp_path/'run';persistent_reference_run(folder,damage)
    report=audit_reference(folder, 0)
    assert report['complete']==(reason is None)
    if reason:assert any(reason in item for item in report['reasons']),report
