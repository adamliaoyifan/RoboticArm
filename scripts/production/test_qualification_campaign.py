"""Official campaign CLI with small owned children, no simulation or ROS."""
import hashlib
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

SCRIPTS=Path(__file__).parent


def fixture_contract(folder,modes):
    folder.mkdir(parents=True,exist_ok=True)
    child=folder/'child.py'
    child.write_text('''import argparse,json,signal,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--evidence',type=Path);p.add_argument('--mode');p.add_argument('--counter',type=Path)
a=p.parse_args();a.evidence.mkdir(parents=True)
with a.counter.open('a') as f:f.write(a.mode+'\\n')
def stop(number,frame):
 with (a.evidence/'signals.txt').open('a') as f:f.write(str(number)+'\\n')
 time.sleep(.35)
 (a.evidence/'cleanup_done').write_text('done')
 raise SystemExit(0)
signal.signal(signal.SIGINT,stop)
if a.mode=='wait':
 (a.evidence/'ready').write_text('ready')
 while True:time.sleep(.01)
if a.mode=='missing':raise SystemExit(1)
run={'capture_complete':a.mode!='capture','missing':[],'residuals_after':[],'outcome':'BOX_LIMIT_REACHED' if a.mode=='healthy' else 'INCOMPLETE','box_count':1}
driver={'capture_complete':True,'completed_boxes':[{'index':1}] if a.mode=='healthy' else [],'stop_classification':{'healthy':'experiment_limit','search':'search_incomplete','execute':'execution_failed'}.get(a.mode,'unclassified_failure')}
(a.evidence/'driver').mkdir();(a.evidence/'manifest.json').write_text(json.dumps(run));(a.evidence/'driver/manifest.json').write_text(json.dumps(driver))
raise SystemExit(0 if a.mode=='healthy' else 1)
''')
    control=folder/'control.json';control.write_text(json.dumps(dict(campaign_id='fixture',state='run')))
    counter=folder/'starts.txt';cases=[]
    for i,mode in enumerate(modes):
        evidence=(folder/f'case{i}').resolve()
        cases.append(dict(id=f'case{i}',evidence=str(evidence),timeout_s=10.,argv=[sys.executable,
            str(child.resolve()),'--evidence',str(evidence),'--mode',mode,'--counter',str(counter.resolve())]))
    contract=dict(schema='qualification-campaign-v1',campaign_id='fixture',
        frozen_files={str(child.resolve()):hashlib.sha256(child.read_bytes()).hexdigest()},cases=cases)
    path=folder/'contract.json';path.write_text(json.dumps(contract))
    return path,control,counter,contract


def command(folder,contract,control):
    return [sys.executable,str(SCRIPTS/'qualification_campaign.py'),'--contract',str(contract),
        '--control',str(control),'--output',str(folder/'owner')]


@pytest.mark.parametrize('mode,required,code,starts', [
    ('healthy', 1, 0, 2), ('search', 1, 1, 1), ('healthy', 2, 1, 1)])
def test_required_product_checkpoint_gates_next_case_through_official_cli(tmp_path, mode, required, code, starts):
    contract, control, counter, value = fixture_contract(tmp_path, [mode, 'healthy'])
    value['cases'][0]['required_completed_boxes'] = required
    contract.write_text(json.dumps(value))
    cmd = command(tmp_path, contract, control)
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=cmd,
        exit_code=result.returncode, stdout=result.stdout, stderr=result.stderr)))
    report = json.loads(result.stdout)
    assert result.returncode == code
    assert report['reason'] == ('DECLARED_CASES_FINISHED' if code == 0 else 'CASE_PRODUCT_GATE_FAILED:case0')
    assert len(counter.read_text().splitlines()) == starts


@pytest.mark.parametrize('kind,modes,expected,reason,starts',[
    ('healthy',['healthy','healthy'],0,'DECLARED_CASES_FINISHED',2),
    ('search',['search','healthy'],0,'DECLARED_CASES_FINISHED',2),
    ('capture',['capture','healthy'],1,'CASE_CAPTURE_INCOMPLETE',1),
    ('execute',['execute','healthy'],1,'CASE_EXECUTION_FAILED',1),
    ('unknown',['unknown','healthy'],1,'CASE_UNCLASSIFIED_STOP',1),
    ('missing_manifest',['missing','healthy'],1,'CASE_MANIFEST_UNAVAILABLE',1),
    ('stopped',['healthy'],1,'CAMPAIGN_STOP_REQUESTED',0),
    ('missing_control',['healthy'],1,'CAMPAIGN_CONTROL_UNAVAILABLE',0),
    ('bad_control',['healthy'],1,'CAMPAIGN_CONTROL_UNAVAILABLE',0),
    ('wrong_identity',['healthy'],1,'CAMPAIGN_CONTROL_INVALID',0),
    ('drift',['healthy'],1,'CAMPAIGN_INPUT_DRIFT',0),
    ('existing_case',['healthy'],1,'CASE_ALREADY_EXISTS',0),
])
def test_official_campaign_has_no_implicit_retry_or_next_case(tmp_path,kind,modes,expected,reason,starts):
    contract,control,counter,value=fixture_contract(tmp_path,modes)
    if kind=='stopped':control.write_text(json.dumps(dict(campaign_id='fixture',state='stop')))
    elif kind=='missing_control':control.unlink()
    elif kind=='bad_control':control.write_text('{bad')
    elif kind=='wrong_identity':control.write_text(json.dumps(dict(campaign_id='other',state='run')))
    elif kind=='drift':(tmp_path/'child.py').write_text('changed')
    elif kind=='existing_case':Path(value['cases'][0]['evidence']).mkdir()
    cmd=command(tmp_path,contract,control)
    process=subprocess.run(cmd,capture_output=True,text=True,timeout=10)
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=cmd,exit_code=process.returncode,
        stdout=process.stdout,stderr=process.stderr)))
    report=json.loads(process.stdout)
    assert process.returncode==expected,process.stderr
    assert report['reason'].startswith(reason)
    assert report['verdict']==('PASS' if expected==0 else 'BLOCKED')
    actual_starts=len(counter.read_text().splitlines()) if counter.exists() else 0
    assert actual_starts==starts


def test_official_campaign_terminal_output_prevents_reinvocation(tmp_path):
    contract,control,counter,_=fixture_contract(tmp_path,['healthy'])
    cmd=command(tmp_path,contract,control)
    first=subprocess.run(cmd,capture_output=True,text=True,timeout=10)
    assert first.returncode==0
    original=(tmp_path/'owner/result.json').read_bytes()
    second=subprocess.run(cmd,capture_output=True,text=True,timeout=10)
    assert second.returncode==1
    assert json.loads(second.stdout)['reason']=='CAMPAIGN_ALREADY_STARTED'
    assert (tmp_path/'owner/result.json').read_bytes()==original
    assert counter.read_text().splitlines()==['healthy']
    (tmp_path/'commands.json').write_text(json.dumps([dict(argv=cmd,exit_code=p.returncode,
        stdout=p.stdout,stderr=p.stderr) for p in (first,second)]))


@pytest.mark.parametrize('stop',['control','wall'])
def test_official_campaign_sends_one_signal_and_waits_for_owned_cleanup(tmp_path,stop):
    contract,control,counter,value=fixture_contract(tmp_path,['wait','healthy'])
    if stop=='wall':
        value['cases'][0]['timeout_s']=.4;contract.write_text(json.dumps(value))
    cmd=command(tmp_path,contract,control)
    with (tmp_path/'stdout.log').open('w') as out,(tmp_path/'stderr.log').open('w') as err:
        process=subprocess.Popen(cmd,stdout=out,stderr=err)
        try:
            end=time.monotonic()+5
            while not (tmp_path/'case0/ready').exists() and time.monotonic()<end:time.sleep(.01)
            assert (tmp_path/'case0/ready').exists()
            if stop=='control':
                for _ in range(2):
                    temporary=tmp_path/'control.tmp';temporary.write_text(json.dumps(dict(campaign_id='fixture',state='stop')))
                    temporary.replace(control);time.sleep(.12)
                process.send_signal(signal.SIGINT)
            code=process.wait(timeout=5)
        finally:
            if process.poll() is None:process.kill();process.wait()
    report=json.loads((tmp_path/'owner/result.json').read_text())
    assert code==1 and report['verdict']=='BLOCKED'
    assert report['reason']==('CAMPAIGN_STOP_REQUESTED' if stop=='control' else 'CAMPAIGN_WALL_LIMIT')
    assert report['cases'][0]['signals_sent']==1
    assert len((tmp_path/'case0/signals.txt').read_text().splitlines())==1
    assert (tmp_path/'case0/cleanup_done').exists()
    assert counter.read_text().splitlines()==['wait']
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=cmd,exit_code=code)))
