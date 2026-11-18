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
        if damage=='pre':times=[t for t in times if t>=92_000_000_000]
        if damage=='post':times=[t for t in times if t<=104_000_000_000]
        if damage=='gap':times=[t for t in times if not 101_000_000_000<t<104_000_000_000]
        db.executemany('insert into messages values(?,?)',[(i,t) for t in times])
    db.commit();db.close()
    if damage=='malformed':(run/'driver/manifest.json').write_text('{bad')
    return stage


@pytest.mark.parametrize('damage,reason',[
    ('healthy',None),('pre','T2_PRE_WINDOW_SHORT'),('post','T2_POST_WINDOW_SHORT'),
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


@pytest.mark.parametrize('rpc_ok',[True,False])
def test_trigger_freezes_pre_and_post_once_without_retry(tmp_path,rpc_ok):
    stage=fixture_window(tmp_path/'run');run=tmp_path/'run'
    (run/'driver/manifest.json').write_text(json.dumps(dict(stages=[stage,dict(stage='failure_stationary_capture',outcome='running')])))
    clock=run/'metrics/health.json';clock.write_text(json.dumps(dict(last_sim_ns=102_000_000_000)))
    calls=[]
    def flush():calls.append('snapshot');return dict(success=rpc_ok,reason='controlled')
    owner=FailureSnapshots(run,flush)
    for _ in range(5):owner.poll()
    assert calls==['snapshot']
    clock.write_text(json.dumps(dict(last_sim_ns=107_000_000_000)))
    for _ in range(5):owner.poll()
    assert len(calls)==2
    state=json.loads((run/'failure_snapshots.json').read_text());assert [r['phase'] for r in state['receipts']]==['pre','post']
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
