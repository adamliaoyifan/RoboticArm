"""Measurement categories and official timing report on retained raw boundaries."""
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest

from timing_measurements import trajectory_measurement,settling_windows,measurement_coverage


def test_planned_winding_is_preserved_and_not_controller_duration():
    points=[NS(positions=[value],time_from_start=NS(sec=t,nanosec=0)) for value,t in [(0,0),(7,2),(14,4)]]
    result=trajectory_measurement(NS(joint_names=['j6'],points=points))
    assert result['planned_joint_travel_rad']==[14]
    assert result['planned_signed_displacement_rad']==[14]
    assert result['point_count']==3 and result['planned_duration_s']==4
    assert 'actual_host_s' not in result


def test_settle_attempts_close_only_on_explicit_stable_sample():
    events=[dict(file=f'{i}_settle_sample.json.gz',host_ns=i*10**9,
        value=dict(stamp_ns=i*2*10**9,stable=stable)) for i,stable in [(1,False),(2,True),(4,False)]]
    result=settling_windows(events)
    assert result[0]['host_s']==1 and result[0]['ros_s']==2
    assert result[1]['status']=='not_evaluated' and result[1]['stable_file'] is None


def test_combined_budget_stop_and_bundled_timer_do_not_prove_timeout_or_geometry():
    report=dict(preparation=[dict(intervals=[dict(stage='bound_candidate',start_host_s=0,end_host_s=8)])],
        native_boundaries=[dict(kind='atlas_ik',request_id='r',reason='DEADLINE_OR_CHECK_CAP',
            request='a',response='b',host_s=.2,start_monotonic_ns=0,end_monotonic_ns=200000000)],execution=[])
    result=measurement_coverage(report)
    assert result['measurements']['geometry']['status']=='not_evaluated'
    assert result['measurements']['ik']['sample_count']==1
    assert result['actual_timeout_branch_status']=='not_evaluated'
    report['native_boundaries'][0]['reason']='RPC_TIMEOUT'
    assert measurement_coverage(report)['actual_timeout_count']==1


@pytest.mark.parametrize('has_incumbent', [False, True])
def test_official_cli_failed_request_join_and_motion_without_feedback(tmp_path, has_incumbent):
    from rclpy.serialization import serialize_message
    from luggage_msgs.action import ExecuteJointOperationV2
    from luggage_msgs.srv import PrepareJointOperationV2
    from moveit_msgs.action import ExecuteTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    run=tmp_path/'run';driver=run/'driver';execution=run/'runtime/execution/one'
    driver.mkdir(parents=True);execution.mkdir(parents=True)
    (run/'manifest.json').write_text(json.dumps(dict(outcome='INCOMPLETE',started_monotonic_ns=0,
        finished_monotonic_ns=20*10**9,stages=[dict(stage='driver',begin=1,elapsed_s=18)])))
    def save(directory,name,raw,stamp,ros_type=None):
        stored=gzip.compress(raw) if name.endswith('.gz') else raw
        (directory/name).write_bytes(stored)
        row=dict(file=name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest(),monotonic_ns=int(stamp*1e9),wall_monotonic=stamp)
        if ros_type:row['ros_type']=ros_type
        return row
    request=PrepareJointOperationV2.Request(request_id='exact-failed-request',budget_s=3.)
    trace = [['timing_interval','root','candidate_geometry',3.,5.,'ok','s']]
    if has_incumbent:
        trace += [['incumbent', 'candidate', [0, 1], 4.], ['search_finished', 5.5, 'PLAN_READY', 1],
                  ['search_completion', {'terminal_reason':'IMPROVEMENT_LIMIT'}],
                  ['outstanding_rpc_at_response', []]]
    response=PrepareJointOperationV2.Response(success=False,
        reason='PREPARATION_SNAPSHOT_CHANGED' if has_incumbent else 'SEARCH_INCOMPLETE',
        trace_json=json.dumps(trace))
    rows=[save(driver,'000_prepare_request.cdr',serialize_message(request),2.,'luggage_msgs.srv._prepare_joint_operation_v2.PrepareJointOperationV2_Request'),
          save(driver,'001_prepare_response.cdr',serialize_message(response),7.,'luggage_msgs.srv._prepare_joint_operation_v2.PrepareJointOperationV2_Response')]
    (driver/'manifest.json').write_text(json.dumps(dict(records=rows,stages=[])))
    goal=ExecuteTrajectory.Goal();goal.trajectory.joint_trajectory.joint_names=['j6']
    goal.trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]),JointTrajectoryPoint(positions=[14.])]
    goal.trajectory.joint_trajectory.points[-1].time_from_start.sec=4
    rows=[save(execution,'000_stage.json.gz',json.dumps(dict(stage='execute_leg',index=0,ros_stamp_ns=0)).encode(),8.),
          save(execution,'001_motion_goal.gz',serialize_message(goal),9.),
          save(execution,'002_motion_dispatch.json.gz',json.dumps(dict(monotonic_ns=10*10**9,planned_duration_ns=4*10**9)).encode(),10.),
          save(execution,'003_motion_terminal.gz',b'terminal',16.),
          save(execution,'004_execute_result.gz',serialize_message(
              ExecuteJointOperationV2.Result(success=True, motion_terminal=True, outcome='COMPLETE')),17.)]
    (execution/'manifest.json').write_text(json.dumps(dict(records=rows)))
    output=tmp_path/'timing.json'
    process=subprocess.run([sys.executable,str(Path(__file__).with_name('timing_report.py')),
        '--run',str(run),'--output',str(output)],capture_output=True,text=True)
    assert process.returncode==0,process.stderr
    report=json.loads(output.read_text());prep=report['preparation'][0]
    assert report['execution'][0]['terminal']['motion_terminal'] is True
    assert prep['request_id']=='exact-failed-request'
    assert prep['configured_budget_s']==3
    assert prep['driver_host_account']['wall_s']==5
    assert prep['driver_host_account']['unassigned_s']==3
    assert prep['search']['first_solution_s'] == (2. if has_incumbent else None)
    assert prep['search']['improvement_s'] == (1.5 if has_incumbent else None)
    assert prep['search']['outstanding_rpc_at_response'] == ([] if has_incumbent else None)
    motion=report['execution'][0]['motions'][0]
    assert motion['planned_duration_s']==4 and motion['actual_host_s']==6
    assert motion['goal']['planned_joint_travel_rad']==[14.]
    account=report['execution'][0]['host_account']
    assert account['covered_union_s']+account['unassigned_s']==account['wall_s']==9
    assert report['measurement_coverage']['measurements']['execution_host_duration']['sample_count']==1
    assert report['measurement_coverage']['measurements']['rtf']['status']=='not_evaluated'
