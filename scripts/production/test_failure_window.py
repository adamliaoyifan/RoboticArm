"""Actual audit CLI and the runner-owned trigger/parent boundary."""
import gzip
import importlib.util
import json
from pathlib import Path
import sqlite3
import subprocess
import sys

import pytest

from failure_window import FailureSnapshots, REQUIRED_TOPICS


def fixture_window(run, damage='healthy'):
    (run/'driver').mkdir(parents=True)
    (run/'metrics').mkdir();(run/'sensor_window').mkdir()
    (run/'manifest.json').write_text(json.dumps(dict(stages=[dict(stage='driver')])))
    stage=dict(stage='box1_prepare',outcome='refused',begin=90.,elapsed_s=10.)
    (run/'driver/manifest.json').write_text(json.dumps(dict(stages=[stage])))
    lines=[dict(kind='joints',monotonic_ns=99_990_000_000,stamp_ns=100_000_000_000),
           dict(kind='joints',monotonic_ns=100_010_000_000,stamp_ns=100_020_000_000)]
    if damage=='bracket':lines=[]
    with gzip.open(run/'metrics/trace.jsonl.gz','wt') as f:
        for r in lines:f.write(json.dumps(r)+'\n')
    db=sqlite3.connect(run/'sensor_window/window.db3');db.executescript('create table topics(id integer primary key,name text);create table messages(topic_id integer,timestamp integer);')
    for i,name in enumerate(REQUIRED_TOPICS):
        if damage=='topic' and i==0:continue
        db.execute('insert into topics values(?,?)',(i,name))
        times=list(range(89_000_000_000,107_000_000_000,100_000_000))
        if damage=='boundary':
            times=list(range(90_000_000_000,106_000_000_000,1_000_000_000))+[105_020_000_000]
        if damage=='pre':times=[t for t in times if t>=92_000_000_000]
        if damage=='post':times=[t for t in times if t<=104_000_000_000]
        if damage=='gap':times=[t for t in times if not 101_000_000_000<t<104_000_000_000]
        db.executemany('insert into messages values(?,?)',[(i,t) for t in times])
    db.commit();db.close()
    if damage=='malformed':(run/'driver/manifest.json').write_text('{bad')
    return stage


@pytest.mark.parametrize('damage,reason',[
    ('healthy',None),('boundary',None),('pre','T2_PRE_WINDOW_SHORT'),('post','T2_POST_WINDOW_SHORT'),
    ('gap','T2_WINDOW_GAP'),('topic','T2_TOPIC_MISSING'),('bracket','T2_FAILURE_CLOCK_BRACKET_MISSING'),
    ('malformed','T2_INPUT_UNAVAILABLE'),
])
def test_official_window_cli_uses_each_high_rate_topic(tmp_path,damage,reason):
    run=tmp_path/'run';fixture_window(run,damage)
    cmd=[sys.executable,str(Path(__file__).with_name('failure_window.py')),'--run',str(run),'--output',str(tmp_path/'audit.json')]
    p=subprocess.run(cmd,capture_output=True,text=True,timeout=10)
    report=json.loads((tmp_path/'audit.json').read_text())
    (tmp_path/'command.json').write_text(json.dumps(dict(argv=cmd,exit_code=p.returncode,stdout=p.stdout,stderr=p.stderr)))
    assert p.returncode==(0 if reason is None else 1),p.stderr
    assert report['verdict']==('PASS' if reason is None else 'INCOMPLETE')
    if reason:assert any(r.startswith(reason) for r in report['reasons'])
    if damage == 'boundary':
        assert set(report['topics']) == set(REQUIRED_TOPICS)
        for topic in report['topics'].values():
            assert topic['pre_failure_lower_bound_s'] == 10
            assert topic['post_failure_lower_bound_s'] == 5
            assert topic['maximum_window_gap_s'] == 1


@pytest.mark.parametrize('rpc_ok',[True,False])
def test_trigger_retains_continuous_window_then_flushes_once_without_retry(tmp_path,rpc_ok):
    stage=fixture_window(tmp_path/'run');run=tmp_path/'run'
    (run/'driver/manifest.json').write_text(json.dumps(dict(stages=[stage,dict(stage='failure_stationary_capture',outcome='running')])))
    clock=run/'metrics/health.json';clock.write_text(json.dumps(dict(last_sim_ns=102_000_000_000)))
    calls=[]
    def flush():calls.append('snapshot');return dict(success=rpc_ok,reason='controlled')
    owner=FailureSnapshots(run,flush)
    for _ in range(5):owner.poll()
    assert calls==[]
    clock.write_text(json.dumps(dict(last_sim_ns=107_000_000_000)))
    for _ in range(5):owner.poll()
    assert calls==[] # leave time for a sample beyond the post boundary
    clock.write_text(json.dumps(dict(last_sim_ns=108_000_000_000)))
    for _ in range(5):owner.poll()
    assert calls==['snapshot']
    state=json.loads((run/'failure_snapshots.json').read_text());assert [r['phase'] for r in state['receipts']]==['post']
    assert all(r['success']==rpc_ok for r in state['receipts'])


def test_malformed_journal_cannot_manufacture_a_trigger(tmp_path):
    run=tmp_path/'run';fixture_window(run,'malformed');calls=[]
    owner=FailureSnapshots(run,lambda:calls.append('bad'))
    owner.poll();assert owner.trigger is None and not calls


@pytest.mark.parametrize('damage',['healthy','pre'])
def test_actual_parent_consumes_official_coverage_verdict(tmp_path,damage):
    run=tmp_path/'run';fixture_window(run,damage)
    spec=importlib.util.spec_from_file_location('runner',Path(__file__).with_name('simulation.py'));module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    manifest=dict(missing=[],capture_complete=True,residuals_after=[])
    module.finish_failure_window(run,manifest)
    assert bool(manifest['missing'])==(damage=='pre')
    assert manifest['failure_window']['verdict']==('PASS' if damage=='healthy' else 'INCOMPLETE')

@pytest.mark.parametrize('state,verdict,reason',[
    ('no_refusal','not_evaluated','NO_REFUSED_STAGE_REACHED'),
    ('not_started','not_evaluated','PRODUCT_DRIVER_NOT_STARTED'),
    ('missing_driver','INCOMPLETE','T2_INPUT_UNAVAILABLE'),
    ('missing_stage','INCOMPLETE','T2_FAILURE_STAGE_MISSING'),
    ('failed_receipt','INCOMPLETE','T2_SNAPSHOT_RPC_FAILED'),
])
def test_missing_samples_and_failed_rpc_never_become_window_pass(tmp_path,state,verdict,reason):
    run=tmp_path/'run';fixture_window(run)
    if state=='no_refusal':(run/'driver/manifest.json').write_text(json.dumps(dict(stages=[],capture_complete=True,outcome='FULL_CYCLE_PASS')))
    elif state=='missing_stage':(run/'driver/manifest.json').write_text(json.dumps(dict(stages=[],outcome='INCOMPLETE')))
    elif state in ('not_started','missing_driver'):
        (run/'driver/manifest.json').unlink()
        if state=='not_started':(run/'manifest.json').write_text(json.dumps(dict(stages=[])))
    else:(run/'failure_snapshots.json').write_text(json.dumps(dict(receipts=[dict(success=False)])))
    cmd=[sys.executable,str(Path(__file__).with_name('failure_window.py')),'--run',str(run),'--output',str(tmp_path/'audit.json')]
    process=subprocess.run(cmd,capture_output=True,text=True,timeout=10);report=json.loads(process.stdout)
    assert report['verdict']==verdict and any(r.startswith(reason) for r in report['reasons'])
    assert process.returncode==(0 if verdict=='not_evaluated' else 1)


@pytest.mark.parametrize('hold,expected', [(False, 'not_evaluated'), (True, 'PASS')])
def test_success_after_pre_pick_recovery_only_requires_window_if_failure_held(tmp_path, hold, expected):
    run = tmp_path / 'run'
    refused = fixture_window(run)
    stages = [refused, dict(stage='execute_retry_1', outcome='pass')]
    if hold:
        stages.append(dict(stage='failure_stationary_capture', outcome='pass'))
    (run / 'driver/manifest.json').write_text(json.dumps(dict(
        stages=stages, capture_complete=True, outcome='FULL_CYCLE_PASS')))
    output = tmp_path / 'audit.json'
    command = [sys.executable, str(Path(__file__).with_name('failure_window.py')),
               '--run', str(run), '--output', str(output)]
    process = subprocess.run(command, capture_output=True, text=True, timeout=10)
    report = json.loads(output.read_text())
    assert process.returncode == 0, process.stderr
    assert report['verdict'] == expected
    if not hold:
        assert report['reasons'] == ['RECOVERED_REFUSALS_ONLY']
        calls = []
        collector = FailureSnapshots(run, lambda: calls.append('unexpected'))
        collector.poll()
        assert not calls and collector.trigger is None


@pytest.mark.parametrize('damage,expected', [('healthy', 'not_evaluated'),
    ('ik_refusal', 'not_evaluated'), ('held', 'INCOMPLETE'), ('product', 'INCOMPLETE'),
    ('prepare', 'INCOMPLETE'), ('real_refusal', 'INCOMPLETE')])
def test_entry_survey_success_applicability_through_official_cli(tmp_path, damage, expected):
    run = tmp_path/'run'
    fixture_window(run)
    stages = [dict(stage='entry_survey', outcome='pass')]
    if damage in ('ik_refusal', 'real_refusal'):
        stages.insert(0, dict(stage='entry_survey_view', outcome='refused', begin=0., elapsed_s=0.,
            reason='INITIAL_OBSERVATION_IK_REFUSED:-31' if damage == 'ik_refusal' else 'OBSERVE_MOVEIT:-6'))
    if damage == 'held':
        stages.append(dict(stage='failure_stationary_capture', outcome='pass'))
    if damage == 'prepare':
        stages.append(dict(stage='box1_prepare', outcome='pass'))
    driver = dict(stages=stages, capture_complete=True, outcome='ENTRY_SURVEY_COMPLETE',
                  product='evaluated' if damage == 'product' else 'not_evaluated', completed_boxes=[])
    (run/'driver/manifest.json').write_text(json.dumps(driver))
    output = tmp_path/'audit.json'
    process = subprocess.run([sys.executable, str(Path(__file__).with_name('failure_window.py')),
        '--run', str(run), '--output', str(output)], capture_output=True, text=True, timeout=10)
    report = json.loads(output.read_text())
    (tmp_path/'command_result.json').write_text(json.dumps(dict(argv=process.args,
        exit_code=process.returncode, stdout=process.stdout, stderr=process.stderr)))
    assert report['verdict'] == expected, report
    assert process.returncode == (0 if expected == 'not_evaluated' else 1)


def test_semantic_action_refusal_reaches_actual_window_cli(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from luggage_sim_runtime.operation_cycle import execute_result_failure
    driver_path = Path(__file__).resolve().parents[2] / 'src/luggage_sim_runtime/scripts/joint_operation_sim_driver.py'
    spec = importlib.util.spec_from_file_location('semantic_driver', driver_path)
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)
    host = SimpleNamespace(stages=[], flush=lambda: None)
    response = SimpleNamespace(result=SimpleNamespace(
        success=False, outcome='CARRY_FAULT', reason='BOUND_NATIVE_ADMISSION_REQUIRED',
        motion_terminal=True, may_have_payload=True))
    clock = iter([90., 100.])
    with monkeypatch.context() as patch:
        patch.setattr(driver.time, 'monotonic', lambda: next(clock))
        returned = driver.OperationSimDriver.stage(
            host, 'box1_execute', lambda: response, result_failure=execute_result_failure)
    assert returned is response  # Cycle owner retains control over recovery.
    run = tmp_path / 'run'
    fixture_window(run)
    host.stages.append(dict(stage='failure_stationary_capture', outcome='running'))
    (run / 'driver/manifest.json').write_text(json.dumps(dict(
        stages=host.stages, outcome='INCOMPLETE')))
    (run / 'metrics/health.json').write_text(json.dumps(dict(last_sim_ns=102_000_000_000)))
    calls = []
    collector = FailureSnapshots(run, lambda: calls.append('snapshot') or dict(success=True))
    collector.poll()
    assert calls == []
    assert collector.trigger['reason'] == 'EXECUTE:CARRY_FAULT:BOUND_NATIVE_ADMISSION_REQUIRED'
    # Complete the post window before the official audit consumes the receipts.
    (run / 'metrics/health.json').write_text(json.dumps(dict(last_sim_ns=108_000_000_000)))
    collector.poll()
    output = tmp_path / 'audit.json'
    process = subprocess.run([sys.executable, str(Path(__file__).with_name('failure_window.py')),
                              '--run', str(run), '--output', str(output)],
                             capture_output=True, text=True, timeout=10)
    assert process.returncode == 0, process.stderr
    assert json.loads(output.read_text())['verdict'] == 'PASS'


@pytest.mark.parametrize('rpc_ok', [True, False])
def test_each_skip_flushes_its_original_window_once(tmp_path, rpc_ok):
    run = tmp_path/'run'
    failed = fixture_window(run)
    stages = [failed, dict(stage='box1_safe_skip', outcome='running')]
    path = run/'driver/manifest.json'
    clock = run/'metrics/health.json'
    calls = []
    collector = FailureSnapshots(run, lambda: calls.append('flush') or dict(success=rpc_ok))
    def poll(value):
        path.write_text(json.dumps(dict(stages=stages)))
        clock.write_text(json.dumps(dict(last_sim_ns=value*10**9)))
        collector.poll()
    poll(102);poll(107)
    assert not calls
    poll(108);poll(109)
    assert calls == ['flush']
    stages.extend([dict(stage='box2_prepare', outcome='refused', begin=115., elapsed_s=5.),
                   dict(stage='box2_safe_skip', outcome='pass')])
    poll(121);poll(127);poll(128)
    assert calls == ['flush', 'flush']
    assert len(collector.skip_triggers)==2 and collector.trigger is None
    assert all(row['success'] is rpc_ok for row in collector.receipts)


@pytest.mark.parametrize('second_clock', [101, 105])
def test_completed_skips_audit_every_window_not_only_last_refusal(tmp_path, second_clock, monkeypatch):
    import failure_window
    from failure_window import audit_window
    reads=[];original=failure_window.read_bag_samples
    monkeypatch.setattr(failure_window,'read_bag_samples',lambda run:reads.append(run) or original(run))
    run = tmp_path/'run'
    first = fixture_window(run)
    second = dict(stage='box2_prepare', outcome='refused', begin=float(second_clock), elapsed_s=0.)
    (run/'driver/manifest.json').write_text(json.dumps(dict(capture_complete=True,
        outcome='BOX_SEQUENCE_PROCESSED_WITH_SKIPS', stages=[first,
        dict(stage='box1_safe_skip', outcome='pass'), second,
        dict(stage='box2_safe_skip', outcome='pass')])))
    with gzip.open(run/'metrics/trace.jsonl.gz', 'at') as stream:
        for offset in (-.01,.01):
            stream.write(json.dumps(dict(kind='joints', monotonic_ns=int((second_clock+offset)*1e9),
                stamp_ns=int((second_clock+offset+.01)*1e9)))+'\n')
    result = audit_window(run)
    assert len(reads)==1
    assert len(result['windows'])==2 and result['windows'][0]['verdict']=='PASS'
    assert result['verdict']==('PASS' if second_clock==101 else 'INCOMPLETE')
    if second_clock==105:
        assert any('T2_POST_WINDOW_SHORT' in reason for reason in result['reasons'])


def terminal_fixture(run, case):
    failed = fixture_window(run)
    retry = dict(stage='box1_execute_retry_1', outcome='refused', begin=100., elapsed_s=1.)
    hold = dict(stage='failure_stationary_capture', outcome='pass', begin=101., elapsed_s=5.)
    skip = dict(stage='box1_safe_skip', outcome='pass')
    second = dict(retry, stage='box2_prepare')
    cases = {
        'consecutive': [dict(failed, stage='entry_survey_view', begin=70.), failed, retry, hold],
        'skip_terminal': [failed, skip, second, hold],
        'skip_no_hold': [failed, skip, second],
        'skip_running': [failed, skip, dict(second, outcome='running')],
        'missing_skip': [skip, second, hold],
        'retry_running': [failed, dict(retry, outcome='running')],
        'hold_only': [dict(hold, outcome='refused')],
        'failed_hold': [failed, dict(hold, outcome='refused')],
        'missing': [dict(failed, outcome='running')],
    }
    (run/'driver/manifest.json').write_text(json.dumps(dict(
        outcome='INCOMPLETE', stages=cases.get(case, [failed, hold]))))
    if case in ('consecutive', 'skip_terminal', 'failed_hold', 'hold_only', 'retry_running', 'skip_running'):
        with gzip.open(run/'metrics/trace.jsonl.gz', 'at') as stream:
            for end in (101, 106):
                for offset in (-10_000_000, 10_000_000):
                    stamp = end*10**9 + offset
                    stream.write(json.dumps(dict(kind='joints', monotonic_ns=stamp, stamp_ns=stamp))+'\n')
    if case in ('backward', 'jump', 'host_gap'):
        with gzip.open(run/'metrics/trace.jsonl.gz', 'wt') as stream:
            for host, stamp in [(99_990_000_000, 100_000_000_000),
                    (101_000_000_000 if case=='host_gap' else 100_010_000_000,
                     {'backward':99, 'jump':102, 'host_gap':100}[case]*10**9)]:
                stream.write(json.dumps(dict(kind='joints', monotonic_ns=host, stamp_ns=stamp))+'\n')
    if case == 'rpc':
        (run/'failure_snapshots.json').write_text(json.dumps(dict(receipts=[dict(success=False)])))
    if case == 'final_rpc':
        (run/'snapshot.json').write_text(json.dumps(dict(success=False, reason='SNAPSHOT_RESPONSE_TIMEOUT')))
    if case == 'abort_rpc':
        (run/'manifest.json').write_text(json.dumps(dict(stages=[dict(stage='driver')],
            exception_snapshot=dict(success=False, reason='no reply'))))


@pytest.mark.parametrize('case,reason', [
    ('consecutive', None), ('skip_terminal', None), ('failed_hold', None),
    ('skip_no_hold', '1:T2_FAILURE_CLOCK_BRACKET_MISSING'),
    ('skip_running', 'T2_FAILURE_STAGE_MISSING'), ('retry_running', 'T2_FAILURE_STAGE_MISSING'),
    ('missing_skip', 'T2_FAILURE_STAGE_MISSING'),
    ('hold_only', 'T2_FAILURE_STAGE_MISSING'), ('missing', 'T2_FAILURE_STAGE_MISSING'),
    ('backward', 'T2_FAILURE_CLOCK_BRACKET_INVALID'), ('jump', 'T2_FAILURE_CLOCK_BRACKET_INVALID'),
    ('host_gap', 'T2_FAILURE_CLOCK_BRACKET_INVALID'), ('rpc', 'T2_SNAPSHOT_RPC_FAILED'),
    ('final_rpc', 'T2_SNAPSHOT_RPC_FAILED'), ('abort_rpc', 'T2_SNAPSHOT_RPC_FAILED'),
])
def test_terminal_failure_cli(tmp_path, case, reason):
    run = tmp_path/'run'
    terminal_fixture(run, case)
    output = tmp_path/'audit.json'
    process = subprocess.run([sys.executable, str(Path(__file__).with_name('failure_window.py')),
        '--run', str(run/'manifest.json'), '--output', str(output)], capture_output=True, text=True, timeout=10)
    assert process.returncode == (1 if reason else 0), process.stdout + process.stderr
    report = json.loads(output.read_text())
    assert report['verdict'] == ('INCOMPLETE' if reason else 'PASS')
    if reason:
        assert any(item.endswith(reason) for item in report['reasons'])
    if case in ('skip_terminal', 'skip_no_hold'):
        assert report['schema'] == 'failure-window-v2'
        assert [w['failure_stage']['stage'] for w in report['windows']] == ['box1_prepare','box2_prepare']
    if case in ('consecutive', 'failed_hold', 'hold_only'):
        collector = FailureSnapshots(run, lambda: pytest.fail('no post clock'))
        collector.poll()
        assert collector.trigger == report.get('failure_stage')
        if case != 'hold_only':
            expected = 'box1_execute_retry_1' if case == 'consecutive' else 'box1_prepare'
            assert collector.trigger['stage'] == expected


def test_interrupted_post_rpc_is_durable_and_never_retried(tmp_path):
    run = tmp_path/'run'
    terminal_fixture(run, 'consecutive')
    calls = []
    def flush():
        calls.append('post')
        raise KeyboardInterrupt
    collector = FailureSnapshots(run, flush)
    clock = run/'metrics/health.json'
    clock.write_text(json.dumps(dict(last_sim_ns=102_000_000_000)))
    collector.poll()
    clock.write_text(json.dumps(dict(last_sim_ns=108_000_000_000)))
    with pytest.raises(KeyboardInterrupt):
        collector.poll()
    collector.poll()
    assert calls == ['post']
    assert json.loads((run/'failure_snapshots.json').read_text())['receipts'][0]['success'] is False
    result = subprocess.run([sys.executable, str(Path(__file__).with_name('failure_window.py')),
        '--run', str(run/'manifest.json'), '--output', str(tmp_path/'audit.json')],
        capture_output=True, text=True, timeout=10)
    assert result.returncode == 1
    assert json.loads(result.stdout)['reasons'] == ['T2_SNAPSHOT_RPC_FAILED']
