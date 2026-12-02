"""Official recorder/audit CLI controls with synthetic native stdout producers."""
import gzip
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import pytest

SCRIPTS=Path(__file__).parent
RAW=b'pose { name: "fixture" id: 1 position { z: 1 } }\n'


def run_audit(folder, output, code=0):
    cmd=[sys.executable,str(SCRIPTS/'reference_capture_audit.py'),'--run',str(folder),
         '--process-exit-code',str(code),'--output',str(output)]
    result=subprocess.run(cmd,capture_output=True,text=True,timeout=10)
    return result,json.loads(output.read_text())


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
    process,report=run_audit(run,tmp_path/'audit.json',2 if damage=='unexpected_exit' else 1)
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=process.args,
        exit_code=process.returncode,stdout=process.stdout,stderr=process.stderr)))
    healthy=damage in ('healthy','observation','initialization','entry_survey','entry_survey_ik')
    assert process.returncode==(0 if healthy else 1),process.stderr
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
    result,report=run_audit(run,tmp_path/'audit.json',1 if damage=='exit' else 0)
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=result.args,exit_code=result.returncode,
        stdout=result.stdout,stderr=result.stderr)))
    assert result.returncode==(0 if damage=='healthy' else 1),result.stderr
    assert report['verdict']==('PASS' if damage=='healthy' else 'INCOMPLETE')
    if reason:assert any(reason in s for s in report['reasons'])


@pytest.mark.parametrize('kind',['requested','deadline','stream_exit','phase_limit','storage','metadata'])
def test_official_recorder_owns_stop_and_refuses_exhaustion(tmp_path,kind):
    bindir=tmp_path/'bin';bindir.mkdir();fake=bindir/'ign'
    fake.write_text('''#!/usr/bin/python3
import sys,time
if '/pose/info' in ' '.join(sys.argv):
 while True:
  print('header { stamp { sec: 7 } }\\npose { name: "fixture" id: 1 position { z: 1 } orientation { w: 1 } }\\n',flush=True)
  time.sleep(.01)
for n in range(%d):
 print('header { stamp { sec: 7 } }\\ncollision1 { name: "box%%d" }\\ncollision2 { name: "floor" }\\n'%%n,flush=True)
%s
'''%(257 if kind=='phase_limit' else 1,'' if kind=='stream_exit' else 'time.sleep(30)'))
    fake.chmod(0o755)
    folder=tmp_path/'capture'
    command=[sys.executable,str(SCRIPTS/'physics_reference.py'),'--run-dir',str(tmp_path/'runtime'),
        '--output',str(folder),'--contact-topic','/controlled/contacts','--duration-s',
        '0.3' if kind=='deadline' else '20']
    if kind=='storage':command+=['--byte-limit','1']
    if kind=='metadata':command+=['--metadata-limit','1']
    env=dict(os.environ,PATH=str(bindir)+':'+os.environ['PATH'])
    with (tmp_path/'stdout.log').open('wb') as out,(tmp_path/'stderr.log').open('wb') as err:
        process=subprocess.Popen(command,env=env,stdout=out,stderr=err)
        try:
            if kind=='requested':
                end=time.monotonic()+8
                while time.monotonic()<end:
                    try:
                        v=json.loads((folder/'summary.json').read_text())
                        if v['messages'] and v['pose_samples']:break
                    except (OSError,ValueError):pass
                    time.sleep(.02)
                else:pytest.fail('real recorder never observed controlled native stdout')
                import importlib.util
                spec=importlib.util.spec_from_file_location("reference_stop_fixture",SCRIPTS/"simulation.py")
                parent=importlib.util.module_from_spec(spec);spec.loader.exec_module(parent)
                parent.stop(process,signal_group=False)
            code=process.wait(timeout=10)
        finally:
            if process.poll() is None:process.kill();process.wait()
    v=json.loads((folder/'summary.json').read_text())
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=command,exit_code=code)))
    assert code==(0 if kind=='requested' else 1),v
    assert v['capture_complete']==(kind=='requested')
    expected=dict(deadline='REFERENCE_DEADLINE_EXCEEDED',stream_exit='CONTACT_STREAM_EXIT',
        phase_limit='CONTACT_PAIR_PHASE_LIMIT',storage='REFERENCE_STORAGE_LIMIT',metadata='REFERENCE_METADATA_LIMIT')
    if kind!='requested':assert expected[kind] in v['error']


def test_official_recorder_exceeds_legacy_pose_count_with_controlled_clock(tmp_path):
    """Actual CLI; scaled sampler clock only, not a real-time/Gazebo claim."""
    bindir=tmp_path/'bin';bindir.mkdir()
    (bindir/'ign').write_text('''#!/usr/bin/python3
import sys,time
if '/pose/info' in ' '.join(sys.argv):
 while True:
  print('header { stamp { sec: 7 } }\\npose { name: "fixture" id: 1 position { z: 1 } orientation { w: 1 } }\\n',flush=True)
  time.sleep(.01)
while True:
 print('header { stamp { sec: 7 } }\\ncollision1 { name: "box" }\\ncollision2 { name: "floor" }\\n',flush=True)
 time.sleep(.01)
''');(bindir/'ign').chmod(0o755)
    hooks=tmp_path/'clock';hooks.mkdir()
    (hooks/'sitecustomize.py').write_text('''import subprocess,time,sys
if sys.argv[0].endswith('physics_reference.py'):
 original=time.monotonic
 time.monotonic=lambda:original()*1000
''')
    folder=tmp_path/'capture'
    cmd=[sys.executable,str(SCRIPTS/'physics_reference.py'),'--run-dir',str(tmp_path/'runtime'),
        '--output',str(folder),'--contact-topic','/controlled/contacts','--duration-s','1000000']
    env=dict(os.environ,PATH=str(bindir)+':'+os.environ['PATH'],PYTHONPATH=str(hooks)+':'+os.environ.get('PYTHONPATH',''))
    with (tmp_path/'stdout.log').open('wb') as out,(tmp_path/'stderr.log').open('wb') as err:
        p=subprocess.Popen(cmd,env=env,stdout=out,stderr=err)
        try:
            end=time.monotonic()+40
            while p.poll() is None and time.monotonic()<end:
                try:
                    if json.loads((folder/'health.json').read_text())['pose_samples']>=305:break
                except (OSError,ValueError):pass
                time.sleep(.02)
            p.send_signal(signal.SIGINT);code=p.wait(timeout=5)
        finally:
            if p.poll() is None:p.kill();p.wait()
    v=json.loads((folder/'summary.json').read_text())
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=cmd,exit_code=code,
        clock='monotonic scaled1000; subprocess wait clock native; synthetic ign stdout')))
    assert code==0,v
    assert len(v['pose_samples'])>=305
    assert v['capture_complete']


def test_official_recorder_contact_allowance_is_per_phase(tmp_path):
    bindir=tmp_path/'bin';bindir.mkdir();runtime=tmp_path/'runtime'
    fake=bindir/'ign'
    fake.write_text('''#!/usr/bin/python3
import sys,time,json,os
from pathlib import Path
if '/pose/info' in ' '.join(sys.argv):
 while True:
  print('header { stamp { sec: 7 } }\\npose { name: "fixture" id: 1 position { z: 1 } orientation { w: 1 } }\\n',flush=True)
  time.sleep(.01)
def batch():
 for n in range(200):
  print('header { stamp { sec: 7 } }\\ncollision1 { name: "box%%d" }\\ncollision2 { name: "floor" }\\n'%%n,flush=True)
batch()
p=Path(%r)/'execution'/'operation';p.mkdir(parents=True)
(p/'manifest.json').write_text(json.dumps({'phase':'EXECUTING','records':[]}))
time.sleep(1.5)
batch()
time.sleep(30)
'''%str(runtime));fake.chmod(0o755)
    folder=tmp_path/'capture'
    cmd=[sys.executable,str(SCRIPTS/'physics_reference.py'),'--run-dir',str(runtime),
        '--output',str(folder),'--contact-topic','/controlled/contacts','--duration-s','20']
    env=dict(os.environ,PATH=str(bindir)+':'+os.environ['PATH'])
    with (tmp_path/'stdout.log').open('wb') as out,(tmp_path/'stderr.log').open('wb') as err:
        p=subprocess.Popen(cmd,env=env,stdout=out,stderr=err)
        try:
            end=time.monotonic()+8
            while p.poll() is None and time.monotonic()<end:
                try:
                    v=json.loads((folder/'summary.json').read_text())
                    if len(v['pairs'])==400:break
                except (OSError,ValueError):pass
                time.sleep(.03)
            p.send_signal(signal.SIGINT);code=p.wait(timeout=5)
        finally:
            if p.poll() is None:p.kill();p.wait()
    v=json.loads((folder/'summary.json').read_text())
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=cmd,exit_code=code)))
    assert code==0,v
    assert v['capture_complete'] and len(v['pairs'])==400
    assert len({row['phase'] for row in v['pairs']})==2


@pytest.mark.parametrize('damage',['healthy','missing'])
def test_parent_consumes_actual_reference_cli_and_vetoes_product_pass(tmp_path,damage):
    # Actual production parent audit consumer and final_result, not a claim that
    # synthetic inputs exercised Gazebo or all of simulation.main.
    import importlib.util
    spec=importlib.util.spec_from_file_location('reference_parent_fixture',SCRIPTS/'simulation.py')
    parent=importlib.util.module_from_spec(spec);spec.loader.exec_module(parent)
    folder=tmp_path/'run';reference_run(folder)
    if damage=='missing':(folder/'reference/0_pose.txt.gz').unlink()
    manifest=dict(capture_complete=True,missing=[],residuals_after=[])
    parent.finish_reference_capture(folder,manifest,0)
    verdict,code=parent.final_result(manifest,0,start=True,three_box=True)
    (tmp_path/'parent_verdict.json').write_text(json.dumps(dict(verdict=verdict,exit_code=code,manifest=manifest)))
    assert (verdict,code)==(('THREE_BOX_PASS',0) if damage=='healthy' else ('INCOMPLETE',1))
    assert manifest['reference_audit']['complete']==(damage=='healthy')


@pytest.mark.parametrize('boundary',['client_exit','launch_exit','runtime_metrics_exit','reference_exit','client_deadline'])
def test_parent_wait_distinguishes_actual_process_stop_boundaries(tmp_path,boundary):
    import importlib.util
    spec=importlib.util.spec_from_file_location('reference_wait_fixture',SCRIPTS/'simulation.py')
    parent=importlib.util.module_from_spec(spec);spec.loader.exec_module(parent)
    processes=[]
    try:
        for name in ['client_exit','launch_exit','runtime_metrics_exit','reference_exit']:
            p=subprocess.Popen([sys.executable,'-c','import time;time.sleep(30)'])
            processes.append(p)
            if name==boundary:p.terminate();p.wait(timeout=3)
        reason=parent.wait_owned_client(*processes,time.monotonic()+(.1 if boundary=='client_deadline' else 3))
        (tmp_path/'wait_result.json').write_text(json.dumps(dict(expected=boundary,actual=reason,
            pids=[p.pid for p in processes],returncodes=[p.poll() for p in processes])))
        assert reason==boundary
    finally:
        for p in processes:
            if p.poll() is None:p.terminate()
            p.wait(timeout=3)
