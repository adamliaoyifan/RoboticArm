"""Offline corpus boundaries; generated messages, no live graph or certifier."""
import copy
import gzip
import hashlib
import io
import json
from pathlib import Path
import tarfile

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation

from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.msg import JointOperationLegV2, JointOperationPlanV2
from luggage_msgs.srv import PrepareJointOperationV2
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_planning.eval.operation_corpus import pair_driver_records, prepare_spans, completed_execution, execution_for_plan
from luggage_planning.eval.operation_corpus_assets import recorded_assets
from luggage_planning.eval.operation_record_files import CorpusWriter, boundary_bytes, digest, verify_corpus
from luggage_planning.eval.operation_strata import STRATA, classify_case, inventory_strata
from luggage_planning.placement_prior.contracts import Transform


def record(folder,name,message,*,boundary=None,compressed=False):
    raw=message if isinstance(message,bytes) else serialize_message(message)
    stored=gzip.compress(raw,mtime=0) if compressed else raw
    (folder/name).write_bytes(stored)
    return dict(file=name,bytes=len(raw),sha256=digest(raw),
        encoding='gzip' if compressed else 'raw',stored_sha256=digest(stored),
        ros_type=type(message).__module__+'.'+type(message).__name__,boundary=boundary)


@pytest.fixture
def pair(tmp_path):
    request=PrepareJointOperationV2.Request(request_id='case')
    plan=JointOperationPlanV2(request_id='case',plan_digest='original')
    response=PrepareJointOperationV2.Response(success=True,plan=plan)
    rows=[record(tmp_path,'0',request,boundary='prepare_request'),
          record(tmp_path,'1',response,boundary='prepare_response'),
          record(tmp_path,'2',ExecuteJointOperationV2.Goal(plan=plan)),
          record(tmp_path,'3',ExecuteJointOperationV2.Impl.GetResultService.Response(status=4))]
    return tmp_path,rows


def test_serial_driver_and_native_spans_bind_explicit_identity(pair):
    folder,rows=pair
    prepared,executed=pair_driver_records(folder,rows)
    spans=prepare_spans(folder,rows[:2])
    assert list(prepared)==list(executed)==list(spans)==['case']
    assert prepared['case'][1]==spans['case'][0]
    assert prepared['case'][3].plan==executed['case'][0][1].plan
    copied=copy.deepcopy(prepared['case'][1])
    replacement=record(folder,'copy',copied,boundary='prepare_request')
    assert prepare_spans(folder,[replacement,rows[1]])['case'][0]==copied


@pytest.mark.parametrize('indices',[[1],[0],[0,0,1],[0,1,0,1],[0,1,2],[0,1,3],[0,1,2,2,3],[2,3]])
def test_missing_duplicate_and_ambiguous_driver_boundaries_refuse(pair,indices):
    folder,rows=pair
    with pytest.raises(ValueError):pair_driver_records(folder,[rows[i] for i in indices])


@pytest.mark.parametrize('indices',[[1],[0],[0,0,1],[0,1,0,1]])
def test_native_preparation_spans_never_guess_missing_join(pair,indices):
    folder,rows=pair
    with pytest.raises(ValueError):prepare_spans(folder,[rows[i] for i in indices])


def test_prepare_response_wrong_request_id_refuses(pair):
    folder,rows=pair
    wrong=PrepareJointOperationV2.Response(success=True,plan=JointOperationPlanV2(request_id='other'))
    rows[1]=record(folder,'wrong',wrong)
    with pytest.raises(ValueError,match='IDENTITY_MISMATCH'):pair_driver_records(folder,rows)


@pytest.mark.parametrize('fault',['none','not_complete','held','wrong_plan','short_route','missing_leg','duplicate_leg','failed_leg','phase','source'])
def test_success_requires_same_plan_and_terminal_controller_legs(tmp_path,fault):
    plan=JointOperationPlanV2(request_id='case',plan_digest='original',legs=[JointOperationLegV2() for _ in range(6)])
    goal=ExecuteJointOperationV2.Goal(plan=copy.deepcopy(plan))
    response=ExecuteJointOperationV2.Impl.GetResultService.Response(status=4)
    response.result.success=True;response.result.outcome='COMPLETE';response.result.motion_terminal=True
    response.result.final_map_source.bound=True;response.result.final_map_source.observed_revision=2
    outcomes=[dict(index=i,submitted=True,success=True,terminal=True,reason='CONTROLLER_SUCCEEDED') for i in range(6)]
    journal=dict(phase='COMPLETE',motion_owned=False,may_have_payload=False)
    if fault=='not_complete':response.result.success=False
    if fault=='held':response.result.may_have_payload=True
    if fault=='wrong_plan':goal.plan.plan_digest='other'
    if fault=='short_route':
        plan.legs=plan.legs[:-1];goal.plan=copy.deepcopy(plan);outcomes.pop()
    if fault=='missing_leg':outcomes.pop()
    if fault=='duplicate_leg':outcomes.append(outcomes[-1])
    if fault=='failed_leg':outcomes[-1]['success']=False
    if fault=='phase':journal['phase']='CARRY_FAULT'
    if fault=='source':response.result.final_map_source.bound=False
    journal['records']=[record(tmp_path,f'{i}_strict_motion_outcome.json.gz',json.dumps(row).encode(),compressed=True)
                        for i,row in enumerate(outcomes)]
    (tmp_path/'journal.json').write_text(json.dumps(journal))
    record(tmp_path,'goal.cdr',goal);record(tmp_path,'response.cdr',response)
    if fault in ('none','not_complete','held'):
        assert completed_execution(goal,response,plan,journal,tmp_path)==(fault=='none')
    else:
        with pytest.raises(ValueError):completed_execution(goal,response,plan,journal,tmp_path)


@pytest.mark.parametrize('fault',['none','planned_only','duplicate','missing_journal','wrong_journal','wrong_plan'])
def test_execution_journal_join_never_substitutes_another_goal(pair,fault):
    folder,rows=pair
    preparations,executions=pair_driver_records(folder,rows)
    plan=preparations['case'][3].plan
    matches=executions['case']
    journal_goal=copy.deepcopy(matches[0][1])
    journals={plan.plan_digest:(folder,{},journal_goal)}
    if fault=='planned_only':matches=[]
    if fault=='duplicate':matches*=2
    if fault=='missing_journal':journals={}
    if fault=='wrong_journal':journal_goal.plan.request_id='other'
    if fault=='wrong_plan':plan.plan_digest='other'
    if fault in ('none','planned_only'):
        result=execution_for_plan(matches,plan,journals)
        assert (result is None)==(fault=='planned_only')
    else:
        with pytest.raises(ValueError):execution_for_plan(matches,plan,journals)


@pytest.mark.parametrize('fault',['raw','stored','size','escape','missing'])
def test_boundary_integrity_and_root_containment(tmp_path,fault):
    row=record(tmp_path,'data.gz',b'input',compressed=True)
    if fault=='raw':row['sha256']='0'*64
    if fault=='stored':row['stored_sha256']='0'*64
    if fault=='size':row['bytes']+=1
    if fault=='escape':row['file']='../outside'
    if fault=='missing':row['file']='missing'
    with pytest.raises(ValueError):boundary_bytes(tmp_path,row)


def test_corpus_dedup_fresh_output_and_later_mutation(tmp_path):
    folder=tmp_path/'corpus';writer=CorpusWriter(folder)
    one=writer.put(b'input');assert one==writer.put(b'input') and len(writer.files)==1
    writer.finish(dict(schema='joint-operation-corpus/1',native_replay='not_run',cases=[dict(input=one)],strata=[]))
    assert verify_corpus(folder)['valid']
    with pytest.raises(FileExistsError):CorpusWriter(folder)
    (folder/one['artifact']).write_bytes(b'changed')
    with pytest.raises(ValueError):verify_corpus(folder)
    (folder/'manifest.json').write_text('{}')
    with pytest.raises(ValueError,match='MANIFEST_HASH'):verify_corpus(folder)


@pytest.fixture
def scene():
    return load_scene_tf_config(str(Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'))


def world_pose(scene,x,yaw):
    xyz,rpy=world_transform(scene,'container_link')
    return Transform(tuple(xyz),tuple(Rotation.from_euler('xyz',rpy).as_quat())).compose(
        Transform((x,0.,1.),tuple(Rotation.from_euler('z',yaw,degrees=True).as_quat())))


@pytest.mark.parametrize('task,depth,heading',STRATA)
def test_all16_strata_use_recorded_container_and_directed_heading(scene,task,depth,heading):
    result=classify_case(task,world_pose(scene,-.1 if depth=='shallow' else .1,heading),scene)
    assert result['status']=='classified'
    assert (result['task_mode'],result['depth_band'],result['heading_deg'])==(task,depth,heading)


@pytest.mark.parametrize('task,yaw',[('default',0),('floor',17),('stack',89.99)])
def test_unclassified_cases_are_not_snapped_or_hidden(scene,task,yaw):
    result=classify_case(task,world_pose(scene,0.,yaw),scene)
    assert result['status']=='unclassified'
    rows=inventory_strata([dict(case_id='case',stratum=result)])
    assert len(rows)==16 and all(r['status']=='missing' for r in rows)


def test_depth_midpoint_and_deterministic_representative(scene):
    result=classify_case('floor',world_pose(scene,0.,0),scene)
    assert result['depth_band']=='deep'
    rows=inventory_strata([dict(case_id=i,stratum=result) for i in ('first','second')])
    available=[r for r in rows if r['status']=='available']
    assert len(available)==1 and available[0]['representative']=='first'


@pytest.mark.parametrize('fault',['none','wire','archive_hash','missing_asset','model','scene'])
def test_assets_use_frozen_archive_and_current_wire_must_match(tmp_path,fault):
    root=tmp_path/'run';(root/'runtime').mkdir(parents=True)
    name='src/luggage_msgs/msg/JointOperationPlanV2.msg'
    wire=(Path(get_package_share_directory('luggage_msgs'))/'msg/JointOperationPlanV2.msg').read_bytes()
    if fault=='wire':wire+=b'\n# wrong recorded contract\n'
    scene_raw=b'container: {}\n'
    files={name:wire,'src/luggage_description/config/scene.yaml':scene_raw,
        'src/luggage_planning/data/atlas.npz':b'npz','src/luggage_planning/data/atlas.yaml':b'yaml',
        'src/luggage_planning/data/qualification.json':b'{}'}
    launch=dict(resolved=dict(scene_tf_config='/install/share/luggage_description/config/scene.yaml'),
        scene_revision=hashlib.md5(scene_raw).hexdigest(),model_sha256=digest(b'robotsemantic'),
        operation_atlas=dict(parameters=dict(atlas_npz='/install/share/luggage_planning/data/atlas.npz',
            atlas_yaml='/install/share/luggage_planning/data/atlas.yaml',
            atlas_qualification_file='/install/share/luggage_planning/data/qualification.json')))
    hashes={key:digest(raw) for key,raw in files.items()}
    if fault=='archive_hash':hashes[name]='0'*64
    if fault=='missing_asset':del files['src/luggage_planning/data/atlas.npz']
    if fault=='model':launch['model_sha256']='0'*64
    if fault=='scene':launch['scene_revision']='0'*32
    with tarfile.open(root/'source.tar.gz','w:gz') as archive:
        for key,raw in files.items():
            info=tarfile.TarInfo(key);info.size=len(raw);archive.addfile(info,io.BytesIO(raw))
    (root/'runtime/robot.urdf').write_bytes(b'robot');(root/'runtime/robot.srdf').write_bytes(b'semantic')
    (root/'runtime/launch.json').write_text(json.dumps(launch))
    (root/'build_receipt.json').write_text(json.dumps(dict(source_after=hashes)))
    (root/'manifest.json').write_text(json.dumps(dict(source_archive='source.tar.gz',revision='historical',
        capture_complete=False,missing=['preserved historical gap'],outcome='INCOMPLETE')))
    writer=CorpusWriter(tmp_path/'output')
    if fault=='none':
        actual,_,assets,provenance=recorded_assets(root,writer)
        assert actual==launch and len(assets)==6
        assert provenance['source_capture_complete'] is False and provenance['source_outcome']=='INCOMPLETE'
    else:
        with pytest.raises((ValueError,KeyError)):recorded_assets(root,writer)


@pytest.mark.parametrize('mode,above_floor',[('floor',0.),('stack',.3)])
def test_autonomous_case_stratum_uses_nominal_support_and_measured_height(scene,mode,above_floor):
    from luggage_description.container_geometry import descriptor_from_scene_config
    geometry = descriptor_from_scene_config(scene)
    xyz,rpy = world_transform(scene,'container_link')
    world_container = Transform(tuple(xyz),tuple(Rotation.from_euler('xyz',rpy).as_quat()))
    height = .25
    pose = world_container.compose(Transform((.1,0.,geometry.floor_z+above_floor+height/2),
                                             (0.,0.,0.,1.)))
    result = classify_case('',pose,scene,box_height_m=height)
    assert result['status']=='classified' and result['task_mode']==mode
    assert result['classification_source']=='nominal_settled_pose_and_measured_height'
    assert classify_case('',pose,scene)['status']=='unclassified'
