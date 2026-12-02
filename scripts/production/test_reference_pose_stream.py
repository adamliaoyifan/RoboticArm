"""Official collector controls: fresh complete frames and owned transport failure."""
import gzip
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import pytest
from test_reference_capture_cli import reference_run, run_audit

SCRIPTS=Path(__file__).parent
FRAME='header { stamp { sec: 7 } }\npose { name: "box" id: 1 position { z: 1 } orientation { w: 1 } }\n\n'


def persistent_reference_run(folder, damage='healthy'):
    """Hash-bound original-frame fixtures for the actual final auditor CLI."""
    import hashlib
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
def test_persistent_reference_auditor_cli(tmp_path,damage,reason):
    folder=tmp_path/'run';persistent_reference_run(folder,damage)
    process,report=run_audit(folder,tmp_path/'audit.json')
    assert process.returncode==(0 if reason is None else 1),report
    assert report['complete']==(reason is None)
    if reason:assert any(reason in item for item in report['reasons']),report


@pytest.mark.parametrize('kind,reason',[
    ('healthy',None),('crash','REFERENCE_POSE_STREAM_EXIT'),
    ('malformed','REFERENCE_POSE_FRAME_INVALID'),('stale','REFERENCE_POSE_STREAM_TIMEOUT'),
    ('stderr','REFERENCE_POSE_STDERR_LIMIT'),('oversize','REFERENCE_POSE_MESSAGE_LIMIT')])
def test_collector_cli_preserves_one_pose_subscription_and_refuses_bad_stream(tmp_path,kind,reason):
    bindir=tmp_path/'bin';bindir.mkdir();fake=bindir/'ign'
    fake.write_text('''#!/usr/bin/python3
import os,resource,signal,sys,time
resource.setrlimit(resource.RLIMIT_CORE,(0,0))
with open(%r,'a') as f:f.write(' '.join(sys.argv[1:])+'\\n')
if '/pose/info' not in ' '.join(sys.argv):
 while True:
  print('header { stamp { sec: 7 } }\\ncollision1 { name: "box" }\\ncollision2 { name: "floor" }\\n',flush=True);time.sleep(.01)
kind=%r;frame=%r
if kind=='crash':
 sys.stdout.write(frame*2);sys.stdout.flush();sys.stderr.write('controlled pose crash\\n');sys.stderr.flush();os.kill(os.getpid(),signal.SIGSEGV)
if kind=='stderr':
 sys.stderr.write('x'*(1024**2+1));sys.stderr.flush();time.sleep(30)
if kind=='oversize':
 sys.stdout.write('x'*(16*1024**2+1));sys.stdout.flush();time.sleep(30)
if kind=='malformed':frame='header { stamp { sec: 7 } }\\npose { name: "bad" }\\n\\n'
if kind=='stale':
 sys.stdout.write(frame*2);sys.stdout.flush();time.sleep(30)
while True:
 sys.stdout.write(frame*2);sys.stdout.flush();time.sleep(.01)
'''%(str(tmp_path/'commands.txt'),kind,FRAME));fake.chmod(0o755)
    runtime=tmp_path/'runtime';runtime.mkdir();output=tmp_path/'capture'
    command=[sys.executable,str(SCRIPTS/'physics_reference.py'),'--run-dir',str(runtime),
             '--output',str(output),'--contact-topic','/controlled/contacts','--duration-s','30']
    with (tmp_path/'stdout').open('wb') as out,(tmp_path/'stderr').open('wb') as err:
        process=subprocess.Popen(command,env=dict(os.environ,PATH=str(bindir)+':'+os.environ['PATH']),stdout=out,stderr=err)
        try:
            if kind in ('healthy','stale'):
                deadline=time.monotonic()+6
                while process.poll() is None and time.monotonic()<deadline:
                    try:
                        report=json.loads((output/'summary.json').read_bytes())
                        if report['pose_samples'] and report['messages']:
                            if kind=='healthy':process.send_signal(signal.SIGINT)
                            else:
                                phase=runtime/'execution/transition';phase.mkdir(parents=True)
                                (phase/'manifest.json').write_text(json.dumps(dict(phase='AFTER',records=[])))
                            break
                    except (OSError,ValueError):pass
                    time.sleep(.02)
            code=process.wait(timeout=12)
        finally:
            if process.poll() is None:process.kill();process.wait()
    report=json.loads((output/'summary.json').read_bytes())
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=command,exit_code=code)))
    assert code==(0 if kind=='healthy' else 1),report
    assert report['capture_complete']==(kind=='healthy')
    if reason:assert reason in report['error']
    poses=[line for line in (tmp_path/'commands.txt').read_text().splitlines() if '/pose/info' in line]
    assert len(poses)==1 and '--num' not in poses[0]
    stream=report['pose_stream'];assert stream['worker_joined']
    if kind=='healthy':
        assert stream['exit_code'] in (0,-15) and not stream['error']
        for row in report['pose_samples']:
            assert row['exit_code'] is None and row['sample_complete'] is True
            assert row['stream_pid']==stream['pid']
            assert gzip.decompress((output/row['file']).read_bytes()).decode()==FRAME
    if kind=='crash':
        assert stream['exit_code']==-11
        assert b'controlled pose crash' in gzip.decompress((output/'pose_stderr.txt.gz').read_bytes())
