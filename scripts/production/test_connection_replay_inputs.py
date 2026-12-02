"""Replay bundle controls; run copied tools against installed ROS messages."""
import gzip
import hashlib
import json
from pathlib import Path

import pytest

from connection_model_resources import model_resources, verify_resources
from connection_replay_inputs import boundary_bytes, digest, freeze_run
from connection_return_inputs import freeze_postplace


def boundary(folder, name, raw, *, encoding='gzip'):
    stored=gzip.compress(raw,mtime=0) if encoding=='gzip' else raw
    (folder/name).write_bytes(stored)
    return dict(file=name,stored_sha256=digest(stored),sha256=digest(raw),encoding=encoding)


def test_boundary_checks_both_hashes_encoding_and_containment(tmp_path):
    row=boundary(tmp_path,'request.gz',b'original bytes')
    assert boundary_bytes(tmp_path,row)==b'original bytes'
    (tmp_path/row['file']).write_bytes(b'corrupt')
    with pytest.raises(ValueError,match='STORED_BOUNDARY_HASH_MISMATCH'):
        boundary_bytes(tmp_path,row)
    row=boundary(tmp_path,'request.gz',b'original bytes');row['sha256']='wrong'
    with pytest.raises(ValueError,match='RAW_BOUNDARY_HASH_MISMATCH'):
        boundary_bytes(tmp_path,row)
    row=boundary(tmp_path,'request.gz',b'original bytes',encoding='unknown')
    with pytest.raises(ValueError,match='UNKNOWN_BOUNDARY_ENCODING'):
        boundary_bytes(tmp_path,row)
    row['file']='../escaped'
    with pytest.raises(ValueError,match='INVALID_BOUNDARY_PATH'):
        boundary_bytes(tmp_path,row)


def test_model_resource_content_changes_refuse_replay(tmp_path):
    mesh=tmp_path/'mesh.stl';mesh.write_bytes(b'mesh one')
    resources=model_resources(f'<robot><link><collision><geometry><mesh filename="{mesh.as_uri()}"/></geometry></collision></link></robot>')
    verify_resources(resources)
    mesh.write_bytes(b'mesh two')
    with pytest.raises(ValueError,match='FROZEN_MODEL_RESOURCE_MISMATCH'):
        verify_resources(resources)


def native_run(tmp_path):
    from luggage_msgs.srv import PlanSnapshotJointPathV2 as Service, PrepareJointOperationV2
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import serialize_message
    runtime=tmp_path/'runtime';folder=runtime/'prepare';folder.mkdir(parents=True)
    urdf=b'<robot name="fixture"/>';srdf=b'<robot name="fixture"/>'
    (runtime/'robot.urdf').write_bytes(urdf);(runtime/'robot.srdf').write_bytes(srdf)
    scene_raw=serialize_message(PlanningScene())
    request=Service.Request(request_id='actual:align',snapshot_id='frozen',
        model_sha256=digest(urdf+srdf),scene_sha256=digest(scene_raw),scene_cdr=scene_raw,
        start_joints=[0.]*6,goal_joints=[.1]*6,budget_s=5.)
    response=Service.Response(request_id=request.request_id,snapshot_id=request.snapshot_id,
        model_sha256=request.model_sha256,scene_sha256=request.scene_sha256,success=False,
        complete=False,reason='DEADLINE')
    rows=[]
    for name,message in [('prepare_request',PrepareJointOperationV2.Request(request_id='owner-1')),
                         ('connection_request',request),('connection_response',response)]:
        row=boundary(folder,name+'.gz',serialize_message(message));row['boundary']=name;rows.append(row)
    (folder/'boundaries.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    return folder,rows


def test_failed_native_call_retains_original_owner_and_unmodified_bytes(tmp_path):
    folder,rows=native_run(tmp_path)
    frozen=freeze_run(tmp_path);call=frozen['calls'][0]
    assert call['owner_request_id']=='owner-1' and call['category']=='align'
    assert call['raw']==boundary_bytes(folder,rows[1])
    assert not call['response'].success and call['response'].reason=='DEADLINE'
    (folder/'boundaries.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows[:-1]))
    with pytest.raises(ValueError,match='MISSING_ORIGINAL_RESPONSE'):
        freeze_run(tmp_path)


def test_freezer_cli_reports_healthy_and_corrupt_capture_without_defaults(tmp_path):
    import subprocess
    import sys
    run=tmp_path/'run';folder,rows=native_run(run)
    script=Path(__file__).with_name('connection_replay_inputs.py')
    healthy=tmp_path/'healthy'
    result=subprocess.run([sys.executable,str(script),'--runs',str(run),'--evidence',str(healthy)],
                          capture_output=True,text=True)
    assert result.returncode==0,result.stderr
    report=json.loads((healthy/'manifest.json').read_text())
    assert report['capture_complete'] and not report['errors'] and not report['workload_complete']
    assert len(report['selected'])==1 and report['selected'][0]['original_reason']=='DEADLINE'
    (folder/rows[1]['file']).write_bytes(b'corrupt')
    rejected=tmp_path/'rejected'
    result=subprocess.run([sys.executable,str(script),'--runs',str(run),'--evidence',str(rejected)],
                          capture_output=True,text=True)
    assert result.returncode==1
    report=json.loads((rejected/'manifest.json').read_text())
    assert not report['capture_complete'] and not report['workload_complete']
    assert 'STORED_BOUNDARY_HASH_MISMATCH' in report['errors'][0]['error']


@pytest.mark.parametrize('attempts',[1,3])
def test_postplace_derivation_excludes_initial_view_and_preserves_original_action(tmp_path,attempts):
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import PlanningScene, Constraints, JointConstraint
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from rclpy.serialization import serialize_message
    runtime=tmp_path/'runtime';runtime.mkdir()
    (runtime/'robot.urdf').write_bytes(b'URDF');(runtime/'robot.srdf').write_bytes(b'SRDF')
    folder=tmp_path/'driver';folder.mkdir();rows=[]
    scene=PlanningScene();scene.robot_state.joint_state.name=['elfin_joint'+str(i) for i in range(1,7)]
    scene.robot_state.joint_state.position=[.2]*6
    goal=MoveGroup.Goal();goal.request.group_name='elfin_arm';goal.request.allowed_planning_time=10.
    goal.request.goal_constraints=[Constraints(joint_constraints=[
        JointConstraint(joint_name=j,position=.7,tolerance_above=.01,tolerance_below=.01)
        for j in scene.robot_state.joint_state.name])]
    result=MoveGroup.Impl.GetResultService.Response(status=4);result.result.error_code.val=1
    def add(name,message):
        raw=serialize_message(message);(folder/name).write_bytes(raw)
        rows.append(dict(file=name,sha256=digest(raw),bytes=len(raw)))
    add('000_initial_observe_pickup_observe_sim_goal.cdr',goal)
    add('001_return_view_apply_o_response.cdr',ApplyPlanningScene.Response(success=True))
    add('002_before_observe_pickup_observe_sim_response.cdr',GetPlanningScene.Response(scene=scene))
    for index in range(attempts):
        result.status=4 if index==attempts-1 else 6
        result.result.error_code.val=1 if index==attempts-1 else -2
        add(f'{3+index*2:03d}_observe_pickup_observe_sim_goal.cdr',goal)
        add(f'{4+index*2:03d}_observe_pickup_observe_sim_result.cdr',result)
    (folder/'manifest.json').write_text(json.dumps(dict(capture_complete=True,records=rows)))
    frozen=freeze_postplace(tmp_path);assert len(frozen['calls'])==attempts
    assert sum(not item['response'].success for item in frozen['calls'])==attempts-1
    call=frozen['calls'][0];assert call['derivation']['kind']=='DERIVED_MOVEGROUP_JOINT_CENTER_BENCHMARK'
    assert list(call['request'].start_joints)==[.2]*6 and list(call['request'].goal_joints)==[.7]*6
    # CDR padding may differ on a second serialization of the same ROS fields.
    # Preservation means retaining the bound original, not reserializing it.
    assert call['derivation']['original_goal_raw']==(folder/rows[3]['file']).read_bytes()
    (folder/rows[3]['file']).write_bytes(b'damaged')
    with pytest.raises(ValueError,match='DRIVER_BOUNDARY_HASH_MISMATCH'):
        freeze_postplace(tmp_path)
