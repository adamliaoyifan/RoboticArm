"""Capacity report controls; fixture outcomes are not product capacity evidence."""
import hashlib
import gzip
import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0,str(Path(__file__).parent))
from capacity_report import summarize_case


def test_completed_prefix_volume_and_placed_are_separate():
    boxes = [dict(index=1,status='complete',placed=True,measured_dimensions=[.5,.4,.2],
                  cycle_host_s=12.,prepare_host_s=3.),
             dict(index=2,status='failed',placed=None,cycle_host_s=4.,prepare_host_s=4.)]
    timing = dict(box_ledger=dict(status='complete',boxes=boxes))
    driver = dict(completed_boxes=[dict(index=1)],stop_classification='search_incomplete')
    result = summarize_case(driver,timing,30)
    assert result['completed_boxes']==1 and result['attempted_boxes']==2
    assert result['placement_unconfirmed_boxes']==1
    assert result['completed_nominal_measured_volume_m3']==pytest.approx(.04)
    assert result['first_incomplete_box']==2
    assert result['capacity_statement']=='observed_completed_prefix'


@pytest.mark.parametrize('damage', ['count','dimensions','missing'])
def test_invalid_counts_and_missing_measurement_refuse(damage):
    driver = dict(completed_boxes=[dict(index=1)],stop_classification='experiment_limit')
    box = dict(index=1,status='complete',placed=True,measured_dimensions=[.5,.4,.2],
               cycle_host_s=12.,prepare_host_s=3.)
    timing = dict(box_ledger=dict(status='complete',boxes=[box]))
    if damage=='count': driver['completed_boxes']=[]
    if damage=='dimensions': box['measured_dimensions']=[0.,.4,.2]
    if damage=='missing': timing['box_ledger']['status']='incomplete'
    with pytest.raises(ValueError):summarize_case(driver,timing,30)


def write_record(folder,name,message,stamp):
    from rclpy.serialization import serialize_message
    raw=serialize_message(message);(folder/name).write_bytes(raw)
    return dict(file=name,ros_type=type(message).__module__+'.'+type(message).__name__,
        bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest(),wall_monotonic=stamp)


@pytest.mark.parametrize('damage,expected', [(None,0),('count',1),('drift',1),('timing',1)])
def test_official_cli_safe_refusal_and_named_damage(tmp_path,damage,expected):
    from luggage_msgs.srv import PrepareJointOperationV2
    run=tmp_path/'run';driver_dir=run/'driver';driver_dir.mkdir(parents=True)
    request=PrepareJointOperationV2.Request(request_id='req',budget_s=300.)
    response=PrepareJointOperationV2.Response(success=False,reason='SEARCH_INCOMPLETE',
        trace_json=json.dumps([['timing_interval','prepare','map_capture',1.1,1.8,'completed',None]]))
    records=[write_record(driver_dir,'0_prepare_request.cdr',request,1.),
             write_record(driver_dir,'1_prepare_response.cdr',response,2.)]
    driver=dict(records=records,completed_boxes=[],capture_complete=True,
        stop_classification='search_incomplete',
        stages=[dict(stage='prepare',begin=1.,elapsed_s=1.,outcome='refused')],
        cycles=[dict(index=1,prefix='',begin=.5,end=2.5,status='failed',placed=None,reason='SEARCH_INCOMPLETE')])
    if damage=='count':driver['completed_boxes']=[dict(index=1)]
    (driver_dir/'manifest.json').write_text(json.dumps(driver))
    (run/'manifest.json').write_text(json.dumps(dict(outcome='INCOMPLETE',box_count=30,
        capture_complete=True,missing=[],residuals_after=[],stages=[],
        started_monotonic_ns=0,finished_monotonic_ns=3_000_000_000)))
    (run/'runtime/prepare').mkdir(parents=True)
    (run/'runtime/prepare/boundaries.jsonl').write_text('')
    if damage!='timing':
        (run/'metrics').mkdir()
        (run/'metrics/trace.jsonl.gz').write_bytes(gzip.compress(b''))
    frozen=tmp_path/'frozen.txt';frozen.write_text('original')
    argv=['simulation.py','--evidence',str(run),'--box-count','30']
    contract=dict(schema='qualification-campaign-v1',campaign_id='control',
        frozen_files={str(frozen):hashlib.sha256(frozen.read_bytes()).hexdigest()},
        cases=[dict(id='seed0',evidence=str(run),argv=argv,timeout_s=10)])
    contract_path=tmp_path/'contract.json';contract_path.write_text(json.dumps(contract))
    owner=dict(schema='qualification-campaign-result-v1',campaign_id='control',verdict='PASS',
        contract_sha256=hashlib.sha256(contract_path.read_bytes()).hexdigest(),
        cases=[dict(id='seed0',evidence=str(run),argv=argv,exit_code=1)])
    owner_path=tmp_path/'owner.json';owner_path.write_text(json.dumps(owner))
    if damage=='drift':frozen.write_text('changed')
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('capacity_report.py')),
        '--contract',str(contract_path),'--owner',str(owner_path),'--output',str(tmp_path/'report')],
        capture_output=True,text=True,timeout=10)
    assert result.returncode==expected,result.stderr+result.stdout
    report=json.loads(result.stdout)
    if damage is None:
        assert report['observed_maximum']==0
        assert report['physical_maximum']=='not_evaluated'
        assert report['cases'][0]['stop_classification']=='search_incomplete'
    elif damage=='count':assert 'CAPACITY_COMPLETED_ARRIVALS_MISMATCH' in str(report['rules'])
    elif damage=='timing':assert 'CAPACITY_TIMING_INCOMPLETE' in str(report['rules'])
    else:assert 'CAMPAIGN_INPUT_DRIFT' in report['reason']


def test_noncontinuous_loaded_arrivals_keep_skip_out_of_count_and_volume():
    complete=dict(status='complete',placed=True,measured_dimensions=[.5,.4,.2],cycle_host_s=12.,prepare_host_s=3.)
    skipped=dict(index=2,status='skipped',placed=False,cycle_host_s=4.,prepare_host_s=2.,
        box_receipt=dict(disposition='SKIPPED',index=2,motion_terminal=True,empty_confirmed=True,
            pickup_clear_confirmed=True,removal_receipt='remove-2',physical_placed=False))
    boxes=[dict(complete,index=1),skipped,dict(complete,index=3)]
    driver=dict(completed_boxes=[dict(index=1),dict(index=3)],stop_classification='experiment_limit')
    result=summarize_case(driver,dict(box_ledger=dict(status='complete',boxes=boxes)),30)
    assert result['loaded_indices']==[1,3] and result['skipped_boxes']==1
    assert result['completed_boxes']==2 and result['completed_nominal_measured_volume_m3']==pytest.approx(.08)
    assert result['capacity_statement']=='observed_completed_subset'
    skipped['box_receipt']['pickup_clear_confirmed']=False
    with pytest.raises(ValueError,match='SKIPPED_RECEIPT_INCOMPLETE'):
        summarize_case(driver,dict(box_ledger=dict(status='complete',boxes=boxes)),30)
