"""Entry policy reaches the real driver gate, with no ROS executor or robot."""
from dataclasses import asdict, replace
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from luggage_gazebo.entry_survey import EntrySurveySettings
from luggage_gazebo.operation_entry_survey import validate_entry_survey_options, EntrySurveyPorts
from test_entry_survey import snapshot
from test_operation_sim_driver import driver_module


def driver_fixture(tmp_path, *, known=True, only=True):
    module = driver_module()
    config = tmp_path/'survey.json'
    config.write_text(json.dumps(asdict(EntrySurveySettings())))
    validity = NS(state='BUILDING', epoch=1, generation=1, observed_revision=0, last_integrated_stamp_ns=0)
    snap = snapshot(() if known else (7,))
    snap = replace(snap, volume=replace(snap.volume, origin_container=(-.1,-.1,.53)))
    events=[]
    host=NS(args=NS(run_dir=str(tmp_path/'runtime'),start=True, entry_survey_config=str(config), entry_survey_only=only,
        map_initialization='observed-only', views=None, view_poses=None), map_backend='observer',
        launch=dict(scene_revision='scene', resolved=dict(observe_pose_name='pickup'),
                    observer_inputs=dict(selected='rgbd',integrated_sensors=['rgbd'])),
        folder=tmp_path, stage=lambda name,fn:(events.append(name),fn())[1], readiness=lambda:None,
        pickup_preparation=NS(settings=None),
        map_session=NS(validity=lambda **kw:validity),
        map_port=NS(config=NS(descriptor=lambda:dict(length=.2,width=.2,floor_z=.53,geometry_hash='hull'),
                            config_digest='a'*64, dimensions_xyz=(2,2,2),resolution_m=.1),
                    capture=lambda **kw:snap),
        record=lambda name,data:events.append(('record',name)),
        capture_failure_state=lambda:[], flush=lambda **kw:events.append(('flush',kw)),
        images={}, sensor_diagnostics={}, joint=None, domain=None, failure_capture=None)
    def observe(name, **kwargs):
        events.append(('motion',name,kwargs))
        if name!='pickup':
            context=kwargs['initialization']
            context.selected='view'+str(len(context.tried))
            validity.state='VALID';validity.observed_revision=1;validity.last_integrated_stamp_ns=1
    host.observe_pose=observe
    return module, host, events


def test_real_driver_entry_only_success_cannot_spawn_prepare_or_execute(tmp_path, monkeypatch):
    module, host, events=driver_fixture(tmp_path)
    monkeypatch.setattr(module,'run_observed_cycle',lambda *a,**kw:pytest.fail('product unit started'))
    assert module.OperationSimDriver.run(host)==0
    assert events[-1][1]['outcome']=='ENTRY_SURVEY_COMPLETE'
    assert events[-1][1]['product']=='not_evaluated'
    moves=[e for e in events if isinstance(e,tuple) and e[0]=='motion']
    assert len(moves)==2 and moves[-1][1]=='pickup'
    assert all(e[2]['protect_unknown_interior'] for e in moves)
    assert 'return_pick_observe' not in events  # old path must not run too


def test_real_driver_one_unknown_blocks_product_with_four_views(tmp_path, monkeypatch):
    module, host, events=driver_fixture(tmp_path,known=False,only=False)
    monkeypatch.setattr(module,'run_observed_cycle',lambda *a,**kw:pytest.fail('Prepare after incomplete survey'))
    assert module.OperationSimDriver.run(host)==1
    assert 'ENTRY_SURVEY_INCOMPLETE' in events[-1][1]['reason']
    assert sum(isinstance(e,tuple) and e[0]=='motion' for e in events)==5


def test_v2_real_driver_partial_map_reaches_cycle_without_declaring_free(tmp_path, monkeypatch):
    module, host, events = driver_fixture(tmp_path, known=False, only=False)
    config = {**asdict(EntrySurveySettings()), 'schema': 'uld_entry_survey_v2'}
    Path(host.args.entry_survey_config).write_text(json.dumps(config))
    class PlanningReached(BaseException):
        pass
    def cycle(driver, **kwargs):
        assert driver.map_port.capture().volume.states[7] == 0
        raise PlanningReached()
    monkeypatch.setattr(module, 'run_observed_cycle', cycle)
    with pytest.raises(PlanningReached):
        module.OperationSimDriver.run(host)
    assert sum(isinstance(e,tuple) and e[0]=='motion' for e in events)==5


def test_return_failure_keeps_placed_box_but_not_completed_cycle(tmp_path, monkeypatch):
    from luggage_msgs.msg import JointOperationPlanV2
    module, host, events = driver_fixture(tmp_path, only=False)
    host.completed_boxes = []
    plan = JointOperationPlanV2(plan_digest='plan', request_id='request')
    monkeypatch.setattr(module, 'run_observed_cycle', lambda *a,**kw:
        (plan, NS(final_map_source=NS(epoch=1, map_revision=2))))
    def failed_return(*a, **kw):
        raise RuntimeError('RETURN_FAULT')
    host.return_to_pick_observation = failed_return
    assert module.OperationSimDriver.run(host) == 1
    assert host.completed_boxes == []
    assert host.cycles[0]['placed'] is True
    assert host.cycles[0]['status'] == 'failed'
    assert host.cycles[0]['reason'] == 'RuntimeError:RETURN_FAULT'


@pytest.mark.parametrize('field,value,reason', [
    ('map_initialization','declared-empty','OBSERVED_OR_VERIFIED'), ('views','a','OWNS_INITIAL_VIEWS'),
    ('view_poses','/named.json','OWNS_INITIAL_VIEWS')])
def test_incompatible_options_fail_before_any_motion(tmp_path,field,value,reason):
    _, host, events=driver_fixture(tmp_path)
    setattr(host.args,field,value)
    with pytest.raises(ValueError,match=reason):
        validate_entry_survey_options(host)
    assert events==[]


def test_reactive_container_jobs_must_be_explicitly_disabled(tmp_path):
    _, host, _=driver_fixture(tmp_path)
    host.pickup_preparation.settings=NS(max_container_view_jobs=1)
    with pytest.raises(ValueError,match='ZERO_REACTIVE'):
        validate_entry_survey_options(host)


def test_verified_record_applies_once_and_is_checked_after_every_capture(tmp_path):
    _, host, events=driver_fixture(tmp_path)
    verified=snapshot(authority='c'*64)
    verified=replace(verified,volume=replace(verified.volume,origin_container=(-.1,-.1,.53)))
    host.map_port.capture=lambda **kw:verified
    host.map_session.validity=lambda **kw:NS(state='VALID',epoch=1,generation=1,
        observed_revision=1,last_integrated_stamp_ns=1)
    applied=[];checked=[]
    record=NS(admit_session=lambda **kw:checked.append(kw))
    host.map_session.apply_verified_empty=lambda value,**kw:applied.append(value)
    host.get_clock=lambda:NS(now=lambda:NS(nanoseconds=123))
    ports=EntrySurveyPorts(host)
    ports.epoch=1;ports.context=NS(verification=record)
    ports.capture(float('inf'));ports.capture(float('inf'))
    assert applied==[record] and len(checked)==2
    def expired(**kw):
        raise ValueError('VERIFICATION_EXPIRED')
    record.admit_session=expired
    with pytest.raises(ValueError,match='VERIFICATION_EXPIRED'):
        ports.capture(float('inf'))
    assert applied==[record]


def test_foreign_verification_cannot_enter_observed_only_survey(tmp_path):
    _, host, _=driver_fixture(tmp_path)
    verified=snapshot(authority='c'*64)
    verified=replace(verified,volume=replace(verified.volume,origin_container=(-.1,-.1,.53)))
    host.map_port.capture=lambda **kw:verified
    host.map_session.validity=lambda **kw:NS(state='VALID',epoch=1,generation=1,
        observed_revision=1,last_integrated_stamp_ns=1)
    ports=EntrySurveyPorts(host)
    ports.epoch=1;ports.context=NS(verification=None)
    with pytest.raises(RuntimeError,match='UNEXPECTED_VERIFICATION'):
        ports.capture(float('inf'))


def test_guarded_entry_action_cannot_retry_the_same_target(tmp_path,monkeypatch):
    from test_startup_observation import setup_launch
    from luggage_gazebo.entry_survey import EntryViewContext
    module=driver_module()
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    goals=[]
    result=module.MoveGroup.Impl.GetResultService.Response(status=6)
    result.result.error_code.val=-2  # INVALID_MOTION_PLAN used to retry this target
    host=NS(launch=setup_launch(tmp_path),extra_views={},images={},joint=None,move='move',
        read_scene=lambda *a,**kw:None,record=lambda *a:None,
        action=lambda client,goal,*a,**kw:(goals.append(goal) or result),
        map_session=NS(validity=lambda **kw:NS(last_integrated_stamp_ns=1)))
    with pytest.raises(RuntimeError,match='OBSERVE_MOVEIT'):
        module.OperationSimDriver.observe_pose(host,'portal_observe_sim',
            initialization=EntryViewContext(1,None,frozenset()),protect_unknown_interior=True)
    assert len(goals)==1
