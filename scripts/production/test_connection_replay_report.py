"""Official report CLI controls; all numeric fixtures are constructed, not runs."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest


def fixture(tmp_path):
    frozen=tmp_path/'inputs.json'
    selected=[dict(input_identity='input-'+str(i),original_request_id='original-'+str(i),
                   budget_s=5.,category='carry',source_request='/constructed/'+str(i)) for i in range(2)]
    frozen.write_text(json.dumps(dict(selected=selected,workload_complete=True)))
    report=dict(input_manifest_sha256=hashlib.sha256(frozen.read_bytes()).hexdigest(),
        capture_complete=True,errors=[],direct_check='off',session_mode='v2',attempts=[])
    for backend in ('legacy','rrt_connect'):
        for seed in range(10):
            for index,item in enumerate(selected):
                report['attempts'].append(dict(backend=backend,seed_index=seed,frozen_index=index,
                    input_identity=item['input_identity'],original_request_id=item['original_request_id'],
                    budget_s=5.,terminal=True,success=True,complete=True,independent_check_valid=True,
                    reason='CHECKED',rpc_wall_s=2. if backend=='legacy' else 1.))
    return frozen,report


def run(tmp_path,frozen,report):
    manifest=tmp_path/'run.json';manifest.write_text(json.dumps(report));output=tmp_path/'result.json'
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('connection_replay_report.py')),
        '--inputs',str(frozen),'--runs',str(manifest),'--configurations','legacy:v2','rrt_connect:v2',
        '--output',str(output)],capture_output=True,text=True)
    (tmp_path/'stdout.log').write_text(result.stdout);(tmp_path/'stderr.log').write_text(result.stderr)
    return result,json.loads(output.read_text()) if output.exists() else None


def test_complete_matrix_reports_paired_costs_without_whole_plan_claim(tmp_path):
    frozen,report=fixture(tmp_path);result,out=run(tmp_path,frozen,report)
    assert result.returncode==0 and out['matrix_complete']
    compared=out['comparisons']['rrt_connect:v2']
    assert compared['paired_valid_count']==20 and compared['median_pair_ratio']==.5
    assert compared['per_input_success_nondecrease']=='pass'
    assert out['configuration_metrics']['legacy:v2']['terminal_rpc_responses']==20
    assert out['configuration_metrics']['legacy:v2']['checked_states_scope']=={'unreported':20}
    assert out['whole_preparation_speedup']==out['physical_closed_loop']==out['capacity']=='not_evaluated'


def test_timing_improvement_cannot_hide_one_input_success_count_regression(tmp_path):
    frozen,report=fixture(tmp_path)
    row=next(row for row in report['attempts'] if row['backend']=='rrt_connect')
    row.update(success=False,complete=False,independent_check_valid=False,reason='DEADLINE',rpc_wall_s=5.)
    result,out=run(tmp_path,frozen,report)
    assert result.returncode==0 and out['matrix_complete']
    assert out['comparisons']['rrt_connect:v2']['observed_success_count_regressions']==[0]
    assert out['comparisons']['rrt_connect:v2']['per_input_success_nondecrease']=='fail'
    assert out['units'][0]['configurations']['rrt_connect:v2']['deadline_penalized_times']['total_s']==14.


def test_missing_attempt_is_not_evaluated_and_not_zero_time(tmp_path):
    frozen,report=fixture(tmp_path);report['attempts'].pop()
    result,out=run(tmp_path,frozen,report)
    assert result.returncode==2 and not out['matrix_complete'] and len(out['missing'])==1
    assert out['comparisons']['rrt_connect:v2']['per_input_success_nondecrease']=='not_evaluated'


@pytest.mark.parametrize('defect,rule',[
    ('duplicate','DUPLICATE_COMPARISON_ATTEMPT'),('identity','REPLAY_INPUT_IDENTITY_MISMATCH'),
    ('hash','COMPARISON_INPUT_MANIFEST_MISMATCH'),('seed','UNDECLARED_SEED_INDEX')])
def test_corrupt_or_duplicated_comparison_is_explicitly_refused(tmp_path,defect,rule):
    frozen,report=fixture(tmp_path)
    if defect=='duplicate':report['attempts'].append(copy.deepcopy(report['attempts'][0]))
    elif defect=='identity':report['attempts'][0]['input_identity']='foreign'
    elif defect=='hash':report['input_manifest_sha256']='foreign'
    else:report['attempts'][0]['seed_index']=99
    result,out=run(tmp_path,frozen,report)
    assert result.returncode==1 and out is None and rule in result.stderr


def test_success_without_independent_check_is_incomplete_evidence(tmp_path):
    frozen,report=fixture(tmp_path)
    report['attempts'][0].pop('independent_check_valid')
    result,out=run(tmp_path,frozen,report)
    assert result.returncode==2 and not out['matrix_complete']
    assert any('SUCCESS_WITHOUT_INDEPENDENT_CHECK' in error for error in out['errors'])
    assert out['comparisons']['rrt_connect:v2']['per_input_success_nondecrease']=='not_evaluated'


@pytest.mark.parametrize('duration',[-1.,float('nan'),float('inf')])
def test_nonfinite_or_negative_timing_is_refused(tmp_path,duration):
    frozen,report=fixture(tmp_path);report['attempts'][0]['rpc_wall_s']=duration
    result,out=run(tmp_path,frozen,report)
    assert result.returncode==1 and out is None and 'INVALID_REPLAY_WALL_TIME' in result.stderr
