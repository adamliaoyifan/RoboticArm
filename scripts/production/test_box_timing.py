"""Per-box accounting rejects identity damage and retains partial failures."""
from copy import deepcopy
import csv
import json
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from box_timing import box_ledger, export_boxes


def sample():
    cycle = dict(index=1, prefix='box1_', begin=10., end=30., status='complete',
                 placed=True, task_id='task', request_id='req', plan_digest='plan')
    stages = [dict(stage='box1_prepare', begin=11., elapsed_s=8., outcome='pass'),
              dict(stage='box1_execute', begin=19., elapsed_s=8., outcome='pass'),
              dict(stage='box1_return_pick_ready', begin=27., elapsed_s=3., outcome='pass')]
    return dict(cycles=[cycle], stages=stages), [dict(request_id='req', start_host_s=12., end_host_s=18.)]


def test_box_cycle_excludes_entry_and_keeps_unattributed_time():
    driver, prep = sample()
    driver['stages'].append(dict(stage='entry_survey', begin=0., elapsed_s=10., outcome='pass'))
    row = box_ledger(driver, prep)['boxes'][0]
    assert row['cycle_host_s'] == 20.
    assert row['prepare_host_s'] == 6.
    assert row['stage_union_s'] == 19.
    assert row['unassigned_host_s'] == 1.
    assert row['measurement_status'] == 'complete'


def test_all_prepare_attempts_retained_without_double_counting_stages():
    driver, prep = sample()
    driver['stages'].append(dict(stage='box1_prepare_inner', begin=12., elapsed_s=6., outcome='pass'))
    prep.append(dict(request_id='retry', start_host_s=18., end_host_s=19.))
    row = box_ledger(driver, prep)['boxes'][0]
    assert len(row['preparations']) == 2 and row['prepare_host_s'] == 7.
    assert row['stage_union_s'] == 19.


def test_failed_box_without_response_is_preserved_not_zero_filled():
    driver, prep = sample()
    driver['cycles'][0].update(status='failed', placed=None, reason='prepare timeout')
    prep[0]['end_host_s'] = None
    row = box_ledger(driver, prep)['boxes'][0]
    assert row['prepare_host_s'] is None and row['placed'] is None
    assert row['measurement_status'] == 'incomplete'
    assert 'preparation response' in row['missing']


@pytest.mark.parametrize('damage', ['duplicate_request','unassigned','duplicate_box','false_completion'])
def test_damage_is_never_silently_counted(damage):
    driver, prep = sample()
    if damage == 'duplicate_request': prep.append(deepcopy(prep[0]))
    if damage == 'unassigned': prep[0]['start_host_s'] = 0.
    if damage == 'duplicate_box': driver['cycles'].append(deepcopy(driver['cycles'][0]))
    if damage == 'false_completion':
        driver['stages'].pop()
        assert box_ledger(driver, prep)['status'] == 'incomplete'
    else:
        with pytest.raises(ValueError): box_ledger(driver, prep)


def test_no_sample_is_not_a_zero_duration_success():
    assert box_ledger({}, [])['status'] == 'not_evaluated'
    assert box_ledger({'cycles': []}, [])['status'] == 'not_evaluated'


def test_export_preserves_full_and_tabular_evidence(tmp_path):
    ledger = box_ledger(*sample())
    output = tmp_path/'boxes'
    export_boxes(ledger, output)
    assert json.loads((output/'boxes.jsonl').read_text())['plan_digest'] == 'plan'
    with (output/'boxes.csv').open() as f:
        assert list(csv.DictReader(f))[0]['prepare_host_s'] == '6.0'
    with pytest.raises(FileExistsError): export_boxes(ledger, output)


def test_official_timing_cli_records_a_failed_box_before_prepare(tmp_path):
    run = tmp_path/'run'; (run/'driver').mkdir(parents=True)
    (run/'manifest.json').write_text(json.dumps(dict(outcome='INCOMPLETE',
        started_monotonic_ns=0, finished_monotonic_ns=5_000_000_000, stages=[])))
    (run/'driver/manifest.json').write_text(json.dumps(dict(records=[], stages=[],
        cycles=[dict(index=1,prefix='',begin=1.,end=2.,status='failed',placed=None,reason='SPAWN_FAILED') ])))
    command = [sys.executable,str(Path(__file__).with_name('timing_report.py')),
        '--run',str(run),'--output',str(tmp_path/'timing.json'),
        '--boxes-directory',str(tmp_path/'boxes')]
    result = subprocess.run(command,capture_output=True,text=True,timeout=10)
    assert result.returncode == 0, result.stderr
    report = json.loads((tmp_path/'timing.json').read_text())
    assert report['product_outcome'] == 'INCOMPLETE'
    row = json.loads((tmp_path/'boxes/boxes.jsonl').read_text())
    assert row['status'] == 'failed' and row['prepare_host_s'] is None


def test_preparation_unavailable_skip_is_measured_from_explicit_clear_receipt():
    driver=dict(cycles=[dict(index=1,prefix='box1_',begin=1.,end=4.,status='skipped',placed=False,
        box_receipt=dict(disposition='SKIPPED',index=1,motion_terminal=True,empty_confirmed=True,
            pickup_clear_confirmed=True,removal_receipt='remove-1'))],
        stages=[dict(stage='box1_safe_skip',begin=2.,elapsed_s=2.,outcome='pass')])
    result=box_ledger(driver,[])
    assert result['status']=='complete' and result['boxes'][0]['status']=='skipped'
    driver['cycles'][0]['box_receipt']['pickup_clear_confirmed']=False
    assert box_ledger(driver,[])['status']=='incomplete'
