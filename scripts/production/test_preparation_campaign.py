"""Constructed CLI controls for planning/judging, never physical run evidence."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest
from preparation_replay_metrics import interval_union, trace_metrics


ROOT=Path(__file__).resolve().parents[2]


def campaign(tmp_path):
    owner=dict(candidate='eit_star',input_manifest_sha256='constructed-input',capture_complete=True,
               errors=[],units=[])
    for backend in ('legacy','eit_star'):
        for seed in range(10):
            for case in range(3):
                value=dict(backend=backend,seed_index=seed,case_index=case,
                    input_manifest_sha256='constructed-input',capture_complete=True,errors=[],
                    processes=[dict(stopped=True,name='constructed',executable_sha256='constructed-binary')],
                    preparation_policy_sha256='constructed-policy',installed_prepare_consumer='constructed-consumer',
                    search_profile=dict(budget_s=1200.,candidate_limit=32,search_mode='joint',
                        max_native_candidates=64,max_branch_attempts=32),configuration=dict(connection_backend=backend,
                    connection_random_seed=seed+1,connection_interface='v2',connection_routing='ordered',connection_direct_check=False,
                    connection_reuse_graph=False),repair='on',success=True,reason='PLAN_READY',budget_s=1200.,
                    first_certificate_s=2. if backend=='legacy' else 1.,prepare_callback_wall_s=600.,
                    total_wall_s=602.,native_certification='complete production port',cpu_allowance=[0,1,2,3])
                path=tmp_path/f'{backend}_{seed}_{case}.json';raw=json.dumps(value).encode();path.write_bytes(raw)
                owner['units'].append(dict(backend=backend,seed_index=seed,case_index=case,terminal=True,
                    capture_complete=True,manifest=str(path),manifest_sha256=hashlib.sha256(raw).hexdigest()))
    return owner


def invoke(tmp_path,owner):
    path=tmp_path/'campaign.json';path.write_text(json.dumps(owner));out=tmp_path/'result.json'
    result=subprocess.run([sys.executable,str(ROOT/'scripts/production/preparation_campaign_report.py'),
        '--campaign',str(path),'--output',str(out)],capture_output=True,text=True)
    (tmp_path/'stdout.log').write_text(result.stdout);(tmp_path/'stderr.log').write_text(result.stderr)
    return result,json.loads(out.read_text()) if out.exists() else None


def change_unit(row,change):
    path=Path(row['manifest']);value=json.loads(path.read_text());change(value)
    raw=json.dumps(value).encode();path.write_bytes(raw);row['manifest_sha256']=hashlib.sha256(raw).hexdigest()


def test_complete_actual_report_cli_retains_physical_not_evaluated(tmp_path):
    result,out=invoke(tmp_path,campaign(tmp_path))
    assert result.returncode==0 and out['matrix_complete'] and out['preparation_gate']=='PASS'
    assert all(case['paired_certified']==10 for case in out['cases'])
    assert out['physical_closed_loop']==out['capacity']=='not_evaluated'


def test_case_regression_survives_aggregate_timing_improvement(tmp_path):
    owner=campaign(tmp_path);row=next(row for row in owner['units'] if row['backend']=='eit_star')
    change_unit(row,lambda value:value.update(success=False,first_certificate_s=None,reason='SEARCH_INCOMPLETE',native_certification='no executable plan'))
    result,out=invoke(tmp_path,owner)
    assert result.returncode==1 and out['matrix_complete']
    assert out['preparation_gate']=='FAIL'
    assert out['cases'][0]['certified_nondecrease']=='fail'
    assert out['cases'][0]['configurations']['eit_star']['deadline_penalized_callback']['total_s']==6600.


def test_missing_unit_is_not_evaluated(tmp_path):
    owner=campaign(tmp_path);owner['units'].pop()
    result,out=invoke(tmp_path,owner)
    assert result.returncode==2 and not out['matrix_complete'] and len(out['missing'])==1
    assert out['performance']=='not_evaluated'


@pytest.mark.parametrize('defect,reason',[('hash','PREPARATION_UNIT_HASH_MISMATCH'),
    ('policy','PREPARATION_UNIT_POLICY_MISMATCH'),('timing','INVALID_PREPARATION_WALL_TIME'),
    ('certificate','SUCCESS_WITHOUT_PREPARATION_CERTIFICATE'),('cpu','PAIRED_PREPARATION_CPU_ALLOWANCE_MISMATCH'),
    ('negative_certificate','INVALID_PREPARATION_FIRST_CERTIFICATE_TIME'),
    ('zero_certificate','INVALID_PREPARATION_FIRST_CERTIFICATE_TIME'),
    ('infinite_certificate','INVALID_PREPARATION_FIRST_CERTIFICATE_TIME'),
    ('late_certificate','INVALID_PREPARATION_FIRST_CERTIFICATE_TIME'),
    ('boolean_certificate','INVALID_PREPARATION_FIRST_CERTIFICATE_TIME'),
    ('short_total','PREPARATION_CALLBACK_OUTSIDE_TOTAL_INTERVAL')])
def test_corruption_is_refused_by_actual_report_cli(tmp_path,defect,reason):
    owner=campaign(tmp_path);row=owner['units'][0]
    if defect=='hash':Path(row['manifest']).write_text('{}')
    elif defect=='policy':change_unit(row,lambda value:value['configuration'].update(connection_direct_check=True))
    elif defect=='timing':change_unit(row,lambda value:value.update(prepare_callback_wall_s=float('inf')))
    elif defect=='certificate':change_unit(row,lambda value:value.update(first_certificate_s=None))
    elif defect=='negative_certificate':change_unit(row,lambda value:value.update(first_certificate_s=-1.))
    elif defect=='zero_certificate':change_unit(row,lambda value:value.update(first_certificate_s=0.))
    elif defect=='infinite_certificate':change_unit(row,lambda value:value.update(first_certificate_s=float('inf')))
    elif defect=='late_certificate':change_unit(row,lambda value:value.update(first_certificate_s=601.))
    elif defect=='boolean_certificate':change_unit(row,lambda value:value.update(first_certificate_s=True))
    elif defect=='short_total':change_unit(row,lambda value:value.update(total_wall_s=599.))
    else:change_unit(row,lambda value:value.update(cpu_allowance=[4,5,6,7]))
    result,out=invoke(tmp_path,owner)
    assert result.returncode==1 and not out['matrix_complete'] and reason in result.stderr
    assert out['preparation_gate']=='not_evaluated' and out['evidence_verdict']=='FAIL'
    assert reason in out['gate_reasons'][0]


def test_stage_overlaps_are_unioned_and_scopes_remain_separate():
    assert interval_union([(0.,20.),(10.,30.)])==30.
    out=trace_metrics([['timing_interval','root','all',0.,30.,'completed'],
        ['timing_interval','child','local',0.,20.,'completed'],
        ['timing_interval','child','local',10.,30.,'completed']])
    assert len(out['stage_intervals'])==2
    assert all(row['union_wall_s']==30. for row in out['stage_intervals'])


def test_accounting_uses_final_counters_without_adding_cumulative_samples():
    from preparation_replay_metrics import session_accounting_metrics
    data=dict(scans=200,wall_s=30.,thread_cpu_s=29.,max_scan_s=.5,
              by_reason={'result':dict(scans=100,wall_s=15.)},latest={'roots':{'results':{'bytes':1000}}})
    trace=[['resource_accounting',128,'result',{},dict(data)],
           ['search_session',dict(accounting=data,retained_bytes=2000,peak_bytes=3000,max_bytes=4000)]]
    out=session_accounting_metrics(trace)
    assert out['status']=='observed' and len(out['records'])==1
    assert out['records'][0]['wall_s']==30. and out['records'][0]['scans']==200
    assert out['records'][0]['latest_roots']['results']['bytes']==1000
    assert session_accounting_metrics(trace[:1])['status']=='not_evaluated'
    data['thread_cpu_s']=float('nan')
    with pytest.raises(ValueError,match='INVALID_SESSION_ACCOUNTING_TIME'):
        session_accounting_metrics(trace)


def test_plan_only_actual_cli_freezes_all_pairs_and_dedicated_resources(tmp_path):
    source=tmp_path/'native.json'
    configs={backend+':v2':dict(independently_valid=2 if backend=='eit_star' else 1,
        deadline_penalized_times=dict(total_s=1.)) for backend in ('rrt_connect','lazy_prm','eit_star','eirm_star')}
    source.write_text(json.dumps(dict(matrix_complete=True,units=[dict(configurations=configs)])))
    inputs=tmp_path/'inputs';inputs.mkdir();(inputs/'manifest.json').write_text(json.dumps(
        dict(capture_complete=True,errors=[],cases=[{}, {}, {}])))
    output=tmp_path/'plan'
    result=subprocess.run([sys.executable,str(ROOT/'scripts/production/preparation_campaign.py'),
        '--inputs',str(inputs),'--comparison',str(source),'--evidence',str(output),
        '--workers','1','--wall-budget-s','12000','--plan-only'],capture_output=True,text=True)
    (tmp_path/'plan_stdout.log').write_text(result.stdout);(tmp_path/'plan_stderr.log').write_text(result.stderr)
    assert result.returncode==0
    report=json.loads((output/'manifest.json').read_text())
    assert report['candidate']=='eit_star' and len(report['plan'])==30
    assert len({(row['seed_index'],row['case_index']) for row in report['plan']})==30
    assert report['plan'][0]['backends']==['legacy','eit_star']
    assert report['plan'][3]['backends']==['eit_star','legacy']
    assert not report['capture_complete'] and report['physical_closed_loop']=='not_evaluated'


def test_twenty_percent_median_and_nonincreasing_p95_are_computed(tmp_path):
    owner=campaign(tmp_path)
    for row in owner['units']:
        if row['backend']=='eit_star':change_unit(row,lambda value:value.update(first_certificate_s=1.7))
    result,out=invoke(tmp_path,owner)
    assert result.returncode==1 and out['matrix_complete'] and out['preparation_gate']=='FAIL'
    assert all(case['first_certificate_median_gain_gate']=='fail' for case in out['cases'])
    assert all(case['first_certificate_p95_gate']=='pass' for case in out['cases'])
    assert any('FIRST_CERTIFICATE_MEDIAN_GAIN_BELOW_20_PERCENT' in reason for reason in out['gate_reasons'])


def test_workers_never_share_physical_cores_including_hyperthreads():
    import os
    from preparation_campaign import worker_cpu_groups
    groups=worker_cpu_groups(os.sched_getaffinity(0),4)
    owners={}
    for number,cpus in enumerate(groups):
        assert len(cpus)==4
        for cpu in cpus:
            path=Path(f'/sys/devices/system/cpu/cpu{cpu}/topology')
            identity=tuple((path/name).read_text().strip() for name in ('physical_package_id','core_id'))
            assert identity not in owners or owners[identity]==number
            owners[identity]=number


def test_plan_metrics_preserve_winding_and_exclude_unobserved_waits():
    from types import SimpleNamespace as N
    from preparation_replay_metrics import plan_metrics
    points=[N(positions=[0.]*6,time_from_start=N(sec=0,nanosec=0)),
            N(positions=[6.28,0,0,0,0,0],time_from_start=N(sec=10,nanosec=500000000))]
    plan=N(certificate_id='constructed-certificate',plan_digest='constructed-digest',
           legs=[N(name='carry',phase='carry',trajectory=N(trajectory=N(points=points)))])
    result=plan_metrics(plan)
    assert result['legs'][0]['joint_polyline_length_rad']==6.28
    assert result['nominal_sequential_leg_duration_s']==10.5
    assert result['certificate_id']=='constructed-certificate'


def test_frozen_clock_is_after_both_recorded_robot_and_observation():
    from types import SimpleNamespace as N
    from preparation_replay_context import replay_ros_stamp_ns
    assert replay_ros_stamp_ns(N(robot_state_stamp_valid=True,robot_state_stamp_ns=2000000000),1000000000)==2001000000
    assert replay_ros_stamp_ns(N(robot_state_stamp_valid=True,robot_state_stamp_ns=1000000000),2000000000)==2001000000
    with pytest.raises(ValueError,match='RECORDED_START_STATE_STAMP_REQUIRED'):
        replay_ros_stamp_ns(N(robot_state_stamp_valid=False,robot_state_stamp_ns=0),1000000000)
