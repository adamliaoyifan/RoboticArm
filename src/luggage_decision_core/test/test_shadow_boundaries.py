"""WP-M0 behavior controls against the installed Python adapters and CLI."""
import copy
import json
from pathlib import Path
import subprocess
import pytest
from ament_index_python.packages import get_package_prefix
from luggage_decision_tools.buffer import BufferState
from luggage_decision_tools.evidence import EvidenceStore, read_cdr
from luggage_decision_tools.inputs import validate_box

MATRIX=Path('/tmp/elfin-planning-cpp-mvp/docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json')
PREFIX=Path('/tmp/elfin-planning-cpp-mvp/install-cpp-joint-mvp')
BASELINE=Path('/tmp/elfin-planning-demand-v2/install-p0a-closed')


def healthy():
    return dict(status='PLAN_READY',elapsed_s=4.,tilt_upper_deg=9.9,raw_tool_arm_minimum_m=.002,
                native_six_leg=True,raw_certificate_bound=True,identity_bound=True,
                capture_complete=True,unique_box=True,previous_cargo_unchanged=True,
                support_valid=True,tilt_interval_verified=True,sample_dt_ns=1e7,closure_error_s=0.)


def cli(tmp_path, facts, phase='controls'):
    package=Path(get_package_prefix('luggage_decision_core'))
    assert package.is_relative_to(PREFIX)
    source=tmp_path/'control.json';source.write_text(json.dumps(facts))
    target=tmp_path/'result'
    command=[str(package/'lib/luggage_decision_core/cpp_joint_shadow'),'--matrix',str(MATRIX),
             '--phase',phase,'--control-input',str(source),'--evidence',str(target),
             '--baseline-prefix',str(BASELINE),'--candidate-prefix',str(PREFIX),
             '--domain','224','--cpus','10','11']
    result=subprocess.run(command,capture_output=True,text=True)
    (tmp_path/'cli.log').write_text(result.stdout+result.stderr)
    return result.returncode,json.loads((target/'result.json').read_text())


def test_installed_cli_healthy(tmp_path):
    code,result=cli(tmp_path,healthy());assert code==0 and result['verdict']=='PASS'


@pytest.mark.parametrize('key,value,reason',[
    ('elapsed_s',10.01,'END_TO_END_DEADLINE'),('tilt_upper_deg',10.1,'CARGO_TILT'),
    ('raw_tool_arm_minimum_m',-.0005,'RAW_TOOL_ARM_COLLISION'),
    ('native_six_leg',False,'NATIVE_SIX_LEG'),('raw_certificate_bound',False,'RAW_CERTIFICATE_BINDING'),
    ('identity_bound',False,'IDENTITY'),('capture_complete',False,'CAPTURE_INCOMPLETE'),
    ('unique_box',False,'DUPLICATE_BOX'),('previous_cargo_unchanged',False,'PREVIOUS_CARGO_MODIFIED'),
    ('support_valid',False,'SUPPORT'),('tilt_interval_verified',False,'TILT_INTERVAL_UNPROVEN'),
    ('sample_dt_ns',10000001.,'SAMPLE_GAP'),('closure_error_s',.001,'TIME_CLOSURE'),
    ('status','NO_CERTIFIED_PLAN_WITHIN_DEADLINE','NO_CERTIFIED_PLAN')])
def test_judge_negative_cli(tmp_path,key,value,reason):
    facts=healthy();facts[key]=value;code,result=cli(tmp_path,facts)
    assert code==1 and reason in result['reasons']


def test_judge_missing_sample_cli(tmp_path):
    facts=healthy();del facts['sample_dt_ns'];code,result=cli(tmp_path,facts)
    assert code==1 and 'MISSING:sample_dt_ns' in result['reasons']


def test_score_not_authorized(tmp_path):
    code,result=cli(tmp_path,healthy(),phase='score')
    assert code==2 and result['reasons']==['SCORING_NOT_AUTHORIZED_WP_M0_M2']


def test_zstd_exact_cdr_and_corruption(tmp_path):
    from rclpy.serialization import serialize_message
    from moveit_msgs.msg import PlanningScene
    raw=serialize_message(PlanningScene(name='cdr-round-trip'))
    store=EvidenceStore(tmp_path/'box');row=store.cdr('request.cdr',raw)
    store.finish(dict(status='control'))
    assert read_cdr(store.root,row)==raw
    data=bytearray((store.root/row['file']).read_bytes());data[-1]^=1
    (store.root/row['file']).write_bytes(data)
    with pytest.raises(ValueError,match='STORED_CDR_HASH_MISMATCH'):read_cdr(store.root,row)


def test_missing_cdr_rejected(tmp_path):
    store=EvidenceStore(tmp_path/'box');row=store.cdr('request.cdr',b'control-boundary')
    (store.root/row['file']).unlink()
    with pytest.raises(FileNotFoundError):read_cdr(store.root,row)


def test_five_visible_buffer_commit_and_no_alias(tmp_path):
    arrivals=[dict(id=f'box{i}',dimensions_wdh=[.5,.4,.3]) for i in range(10)]
    state=BufferState(arrivals,start_joints=[0.]*6)
    view=state.request_view();assert [x['id'] for x in view['visible']]==[f'box{i}' for i in range(5)]
    view['visible'][0]['dimensions_wdh'][0]=99.
    assert state.request_view()['visible'][0]['dimensions_wdh'][0]==.5
    result=dict(parent_digest=state.digest(),status='PLAN_READY',certificate_verified=True,
                box_id='box3',previous_placed=[],placed_box=dict(id='box3',pose=[1,2,3]),retreat_joints=[.1]*6)
    checkpoint=state.commit(result,tmp_path/'checkpoint01.json')
    assert [x['id'] for x in checkpoint['visible']]==['box0','box1','box2','box4','box5']
    assert state.completed_count==1 and json.loads((tmp_path/'checkpoint01.json').read_text())==checkpoint
    result['parent_digest']=state.digest()
    with pytest.raises(ValueError,match='UNAVAILABLE_OR_DUPLICATE_BOX'):state.commit(result,tmp_path/'bad.json')


def test_m8_paired_states_have_independent_visible_and_cargo_ownership(tmp_path):
    arrivals=[dict(id=f'box{i}',dimensions_wdh=[.5,.4,.3]) for i in range(10)]
    baseline=BufferState(arrivals,start_joints=[0.]*6)
    candidate=BufferState(arrivals,start_joints=[0.]*6)
    unchanged=baseline.request_view()
    candidate.commit(dict(parent_digest=candidate.digest(),status='PLAN_READY',certificate_verified=True,
        box_id='box4',previous_placed=[],placed_box=dict(id='box4',pose=[1,2,3]),retreat_joints=[.1]*6),tmp_path/'candidate.json')
    assert baseline.request_view()==unchanged and baseline.completed_count==0
    assert candidate.completed_count==1 and candidate.request_view()['visible'][-1]['id']=='box5'
    assert all(item['id']!='box5' for item in baseline.request_view()['visible'])


@pytest.mark.parametrize('change,reason',[
    ({'box_id':'box8'},'UNAVAILABLE_OR_DUPLICATE_BOX'),
    ({'previous_placed':[{'id':'invented'}]},'PREVIOUS_CARGO_MODIFIED'),
    ({'certificate_verified':False},'UNCERTIFIED_PLACEMENT'),
    ({'parent_digest':'stale'},'STALE_PARENT_STATE')])
def test_buffer_refuses_invalid_commit(tmp_path,change,reason):
    state=BufferState([dict(id=f'box{i}',dimensions_wdh=[.5,.4,.3]) for i in range(10)])
    before=state.request_view()
    result=dict(parent_digest=state.digest(),status='PLAN_READY',certificate_verified=True,
                box_id='box0',previous_placed=[],placed_box={'id':'box0'},retreat_joints=[0.]*6)
    result.update(change)
    with pytest.raises(ValueError,match=reason):state.commit(result,tmp_path/'bad.json')
    assert state.request_view()==before and not (tmp_path/'bad.json').exists()


@pytest.mark.parametrize('dimensions,orientation,valid',[
    ([.5,.4,.3],'wdh',True),([.5,.4,.3],'dwh',True),
    ([.5,.4,.3],'hwd',False),([.5,-.4,.3],'wdh',False),([.5,float('nan'),.3],'wdh',False)])
def test_input_dimensions_and_orientation(dimensions,orientation,valid):
    box=dict(id='box',dimensions_wdh=dimensions,orientation_class=orientation)
    if valid:validate_box(box)
    else:
        with pytest.raises(ValueError):validate_box(box)
