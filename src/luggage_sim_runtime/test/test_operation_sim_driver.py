"""Exercise the diagnostic client's real snapshot/request/lease control flow."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import pytest
from sensor_msgs.msg import JointState
from luggage_msgs.msg import DetectedLuggage,SuctionTopDomainV2
from luggage_msgs.srv import PrepareJointOperationV2
from uld_occ_observer.srv import GetSnapshot,GetValidity,ReleaseSnapshot
from test_pickup_protocol import bind_mujoco_pickup, mujoco_pickup_call, record_mujoco_spawn


def measured_plan(digest='fixture-plan',request_id='fixture-request'):
    """A completed execution fixture carries the measured receipt inputs."""
    from luggage_msgs.msg import JointOperationPlanV2
    plan=JointOperationPlanV2(plan_digest=digest,request_id=request_id)
    plan.predicted_attachment.measured_dimensions_wdh=[.2,.15,.1]
    return plan


def capture_host(module, probe):
    """Bind the capture boundary when the rest of the node is a test port."""
    bind_mujoco_pickup(probe)
    probe.resource_records=[]
    probe.bind_cycle_records=module.OperationSimDriver.bind_cycle_records.__get__(probe)
    if not hasattr(probe,'record'):
        probe.record=lambda *args:probe.resource_records.append(args)
    probe.close_captures=lambda:module.OperationSimDriver.close_captures(probe)
    probe.require_capture_closure=lambda:module.OperationSimDriver.require_capture_closure(probe)
    if not hasattr(probe,'trigger_operation_capture'):
        probe.trigger_operation_capture=lambda:probe.failure_capture.trigger()
    return probe


def session_fixture(host):
    """Mock only the map port; exercise the real shared session in driver tests."""
    from contextlib import contextmanager
    from luggage_mapping.session import OperationMapSession
    from luggage_mapping.reference import MapReference
    from luggage_mapping.observer import ObserverConfiguration
    owner=getattr(host,'launch',{}).get('map_owner')
    config=(ObserverConfiguration.load(owner['geometry_file'],owner['config_file']) if owner else None)
    @contextmanager
    def pin_reference(**kwargs):
        lease=host.call(host.snapshot,GetSnapshot.Request(expected_epoch=int(kwargs['expected_epoch']),
            exact_revision=False,max_age_ms=1000,allow_stale=False),'prepare_snapshot',deadline=kwargs['deadline'])
        try:
            yield MapReference('observer',str(lease.identity.epoch),lease.identity.map_revision,lease.identity.geometry_hash)
        finally:
            host.call(host.release_snapshot,ReleaseSnapshot.Request(handle=lease.handle),'release_prepare_snapshot')
    names={'get_validity':'validity','initialize_empty':'initialize'}
    node=SimpleNamespace(create_client=lambda kind,name:names[name.rsplit('/',1)[-1]])
    return OperationMapSession(node,backend='observer',snapshot_port=SimpleNamespace(config=config,pin_reference=pin_reference),
        scene_revision='scene',call=lambda client,request,deadline,stage:host.call(client,request,stage))


def test_ready_only_driver_never_accesses_map_initializer_or_motion():
    module=driver_module();events=[]
    probe=SimpleNamespace(args=SimpleNamespace(start=False),
        readiness=lambda:events.append('ready'),stage=lambda name,fn:fn(),
        flush=lambda **kw:events.append(kw))
    assert module.OperationSimDriver.run(capture_host(module,probe))==0
    assert events==['ready',dict(outcome='READY_ONLY',capture_complete=True,replay_possible=True)]


def verified_startup_evidence(tmp_path):
    """One fresh run root with a verified controller-probe receipt."""
    import hashlib
    from controller_manager_msgs.msg import ControllerState
    from controller_manager_msgs.srv import ListControllers as ListSrv
    from rclpy.serialization import serialize_message
    from luggage_sim_runtime.controller_probe import write_result
    root=tmp_path/'startup_run';folder=root/'startup'/'controller_manager'
    folder.mkdir(parents=True)
    response=ListSrv.Response()
    for name in ('joint_state_broadcaster','elfin_arm_controller'):
        controller=ControllerState();controller.name=name;controller.state='active'
        response.controller.append(controller)
    records=[]
    for name,message in [('request.cdr',ListSrv.Request()),('response.cdr',response)]:
        raw=serialize_message(message);(folder/name).write_bytes(raw)
        records.append(dict(file=name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest()))
    write_result(folder,dict(ok=True,reason='CONTROLLER_MANAGER_RESPONDED',
        attempt_count=1,response_attempt=1),records,run_scope=str(root.resolve()))
    return root


@pytest.mark.parametrize("active,model,artifact", [
    (True, "current", "qualified"), (False, "current", "qualified"),
    (True, "old", "qualified"), (True, "current", "unqualified"),
])
def test_retired_atlas_refused_before_any_rpc_or_wait(active, model, artifact, tmp_path):
    probe = SimpleNamespace(
        args=SimpleNamespace(evidence=str(verified_startup_evidence(tmp_path)/'driver')),
        launch=dict(model_sha256="current", operation_atlas=dict(
            mode="required", artifact_sha256="qualified")),
        call=lambda *args: pytest.fail("retired activation queried"),
        wait=lambda *args: pytest.fail("advanced to sensors"),
        atlas_status_client=dict(active=active, runtime_model_sha256=model, artifact_sha256=artifact))
    with pytest.raises(ValueError, match="OPERATION_ATLAS_RETIRED"):
        driver_module().OperationSimDriver.readiness(probe)


def test_disabled_atlas_reaches_sensor_readiness(tmp_path):
    def wait(predicate, timeout, reason):
        assert reason == "SENSOR_OR_JOINTS_NOT_READY"
        raise TimeoutError(reason)
    probe = SimpleNamespace(args=SimpleNamespace(evidence=str(verified_startup_evidence(tmp_path)/'driver')),
                            launch=dict(operation_atlas=dict(mode="disabled")), wait=wait)
    with pytest.raises(TimeoutError, match="SENSOR_OR_JOINTS_NOT_READY"):
        driver_module().OperationSimDriver.readiness(probe)


def test_observed_only_runs_exact_requested_views_before_actual_cycle(tmp_path,monkeypatch):
    from test_operation_initialization import startup_probe
    module=driver_module()
    probe,validity,events=startup_probe(tmp_path,monkeypatch)
    validity.state = 'BUILDING'
    probe.args.run_dir=str(tmp_path/'runtime')
    probe.args.start=True;probe.args.views='authorized-one,authorized-two'
    poses=tmp_path/'explicit-poses.yaml'
    poses.write_text('poses: {}\n')
    probe.launch['resolved']['robot_poses_config']=str(poses)
    probe.extra_views={name:dict(valid=True,values=[0.]*6) for name in ('authorized-one','authorized-two','pickup')}
    probe.readiness=lambda:None
    probe.flush=lambda **kwargs:None
    probe.launch['resolved']['observe_pose_name']='pickup'
    probe.observe_pose=module.OperationSimDriver.observe_pose.__get__(probe)
    probe.images={}
    probe.read_scene=lambda name:None
    probe.joint.position[-1] = .0005
    probe.launch['resolved']['scene_tf_config'] = str(
        Path(__file__).parents[2]/'luggage_description/config/scene_tf_deploy_update.yaml')
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    def execute(host, goal, name, *, timeout):
        events.append(('view',name.removeprefix('observe_')))
        assert goal.planning_options.planning_scene_diff.world.collision_objects
        validity.state='VALID'
    monkeypatch.setattr(module,'execute_observation_goal',execute)
    class ReachedActualCycle(BaseException):
        pass
    def cycle(*args,**kwargs):
        raise ReachedActualCycle()
    monkeypatch.setattr(module,'run_observed_cycle',cycle)
    with pytest.raises(ReachedActualCycle):module.OperationSimDriver.run(capture_host(module,probe))
    assert [event for event in events if event[0]=='view']==[
        ('view','authorized-one'),('view','authorized-two'),('view','pickup')]
    summary, = [json.loads(value) for key,value in events if key=='startup_acquisition.json']
    first, second = summary['views']
    assert first['prior_stamp_ns'] == 0
    assert second['prior_stamp_ns'] == first['last_integrated_stamp_ns']
    assert second['last_integrated_stamp_ns'] > second['settled_stamp_ns']
    assert summary['known_free_volume_cells'] == 63
    assert summary['floor_support_area_m2'] == pytest.approx(.15)
    assert summary['observed_revision'] == second['observed_revision']
    pickup = summary['return_to_pickup']
    assert pickup['target_rad'] == [0.]*6
    assert pickup['achieved_rad'] == pickup['deviation_rad'] == [.0005]+[0.]*5
    assert pickup['tolerance_rad'] == .01
    assert pickup['settled_stamp_ns'] > summary['last_integrated_stamp_ns']


def driver_module():
    import os
    from ament_index_python.packages import get_package_prefix
    if os.environ.get('G_INGRESS_TEST_MODE') == 'installed':
        path = Path(get_package_prefix('luggage_sim_runtime'))/'lib/luggage_sim_runtime/joint_operation_sim_driver.py'
    else:
        path = Path(__file__).parents[1]/'scripts/joint_operation_sim_driver.py'
    spec=importlib.util.spec_from_file_location('operation_client_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('damage',[None,'model','scene','empty','shape','nan','invalid'])
def test_explicit_observation_views_are_model_bound_goals(tmp_path,damage):
    module=driver_module()
    launch=dict(model_sha256='model',scene_revision='scene')
    record=dict(schema='diagnostic_observation_poses_v1',**launch,
        poses={'measured_geometry_goal':dict(valid=True,values=[0.]*6)})
    if damage=='model':record['model_sha256']='other'
    elif damage=='scene':record['scene_revision']='other'
    elif damage=='empty':record['poses']={}
    elif damage=='shape':record['poses']['measured_geometry_goal']['values']=[0.]*5
    elif damage=='nan':record['poses']['measured_geometry_goal']['values'][0]=float('nan')
    elif damage=='invalid':record['poses']['measured_geometry_goal']['valid']=False
    path=tmp_path/'views.json';path.write_text(json.dumps(record))
    if damage:
        with pytest.raises(ValueError,match='OBSERVATION_VIEW'):module.load_diagnostic_views(path,launch)
    else:
        assert module.load_diagnostic_views(path,launch)==record['poses']
        assert module.load_diagnostic_views(None,launch)=={}


@pytest.mark.parametrize('success',[True,False])
@pytest.mark.parametrize('task_mode',[None,'floor','stack'])
def test_prepare_binds_repository_identity_and_releases_lease_on_refusal(monkeypatch,tmp_path,success,task_mode):
    module=driver_module()
    detection=DetectedLuggage(id='measured')
    domain=SuctionTopDomainV2(generation=3,domain_sha256='observed')
    monkeypatch.setattr('luggage_sim_runtime.operation_pickup.wait_observed_detection',lambda *a,**k:(detection,domain))
    lease=GetSnapshot.Response(status='OK',handle='2:7')
    lease.identity.epoch=2;lease.identity.map_revision=5;lease.identity.geometry_hash='current-geometry'
    lease.validity.epoch=2;lease.validity.generation=4;lease.validity.state='VALID'
    transitions=GetValidity.Response(epoch=2,map_revision=1,geometry_hash='old')
    requests=[]
    def call(client,request,name,**kwargs):
        requests.append((client,request))
        if client=='validity':return transitions
        if client=='snapshot':
            assert request.expected_epoch==2 and not request.exact_revision
            assert request.max_age_ms==1000 and not request.allow_stale
            return lease
        if client=='release':return ReleaseSnapshot.Response(status='OK')
        assert client=='prepare'
        assert request.expected_map_revision==5 and request.geometry_hash=='current-geometry'
        assert request.placement_task_mode==(task_mode or '') and not request.slots
        return PrepareJointOperationV2.Response(success=success,reason='diagnostic',trace_json='[]')
    probe=SimpleNamespace(detect='detect',domain=domain,validity='validity',snapshot='snapshot',
        release_snapshot='release',prepare='prepare',call=call,record=lambda *a:None,
        joint=JointState(name=module.JOINTS,position=[0.]*6),images={},
        launch={'model_sha256':'model','resolved':{'operation_prepare_budget_s':300.}},
        folder=tmp_path,pickup_capture=None,pickup_task_id='test-task')
    probe.map_session=session_fixture(probe)
    probe.pickup_preparation=module.ObservedPickupPreparation(probe)
    if success:module.OperationSimDriver.plan(probe,task_mode=task_mode)
    else:
        with pytest.raises(RuntimeError,match='PREPARE:diagnostic'):
            module.OperationSimDriver.plan(probe,task_mode=task_mode)
    assert requests[-1][0]=='release' and requests[-1][1].handle=='2:7'


@pytest.mark.parametrize('replan',[False,True])
@pytest.mark.parametrize('capture',[False,True])
@pytest.mark.parametrize('held_failure',[False,True])
def test_explicit_start_declares_empty_without_mandatory_portal_motion(tmp_path,monkeypatch,replan,capture,held_failure):
    module=driver_module()
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    from luggage_msgs.msg import JointOperationPlanV2
    from test_joint_operation_observer import configuration
    config,geometry,config_file=configuration(tmp_path)
    calls=[];poses=[];actions=[];capture_events=[]
    def call(client,request,name,*args):
        calls.append((client,request))
        if client=='validity':return SimpleNamespace(epoch=1)
        if client=='initialize':
            assert capture_events==(['trigger'] if capture else [])
            assert request.declared_by=='explicit_operator_start'
            assert request.geometry_hash==config.descriptor()['geometry_hash']
            return SimpleNamespace(status='OK')
        return mujoco_pickup_call(probe.current_arrival_index, client, request)
    def action(*args):
        actions.append(args)
        refused=held_failure or (replan and len(actions)==1)
        return SimpleNamespace(result=SimpleNamespace(success=not refused,outcome='CARRY_FAULT' if held_failure else 'STOPPED',
            motion_terminal=True,may_have_payload=held_failure,reason='BOUND_NATIVE_ADMISSION_REQUIRED',
            final_map_source=SimpleNamespace(epoch=2,map_revision=len(actions))))
    probe=SimpleNamespace(args=SimpleNamespace(run_dir=str(tmp_path/'runtime'),start=True,views=None,
        map_initialization='declared-empty',prepick_replans=int(replan),capture_operation=capture,failure_hold_s=0.),
        failure_capture=SimpleNamespace(dropped=0,trigger=lambda:capture_events.append('trigger'),close=lambda:capture_events.append('close')),
        extra_views={},folder=tmp_path,completed_boxes=[],stages=[],sensor_diagnostics={},joint=None,record=lambda *a:None,
        launch={'resolved':{'observe_pose_name':'pickup'},'map_owner':{
            'geometry_file':str(geometry),'config_file':str(config_file)}},
        validity='validity',initialize='initialize',spawn='spawn',finalize='finalize',execute='execute',call=call,
        readiness=lambda:None,observe_pose=lambda p,**kwargs:poses.append(p),
        return_to_pick_observation=lambda plan,**kwargs:poses.append('next_ready' if kwargs else 'retry_pick'),
        plan=lambda **kw:(measured_plan(),DetectedLuggage(),SuctionTopDomainV2(instance_id='observed-instance')),
        action=action,execute_prepared=lambda plan,detection,domain,name:action('execute',
            module.ExecuteJointOperationV2.Goal(plan=plan,detection=detection,top_domain=domain),name,610.),
        flush=lambda **kwargs:None,capture_failure_state=lambda:None,domain=None,images={})
    probe.stage=lambda name,fn,**kw:module.OperationSimDriver.stage(probe,name,fn,**kw)
    probe.hold_failure_capture=lambda:dict(complete=True)
    probe.map_session=session_fixture(probe)
    assert module.OperationSimDriver.run(capture_host(module,probe))==(1 if held_failure else 0)
    retried=replan and not held_failure
    assert poses==(['pickup','retry_pick'] if retried else ['pickup'])+([] if held_failure else ['next_ready'])
    assert [c for c,_ in calls]==['validity','initialize','spawn']+([] if held_failure else ['finalize'])
    assert len(actions)==1+int(retried)
    executed=[row for row in probe.stages if row['stage'].startswith('execute')]
    assert [row['outcome'] for row in executed]==(['refused'] if held_failure else ['refused','pass'] if replan else ['pass'])
    if held_failure or replan:
        assert executed[0]['reason'].startswith('EXECUTE:')
        assert executed[0]['elapsed_s']>=0
    assert any(row['stage']=='failure_stationary_capture' for row in probe.stages) is held_failure
    assert all(a[1].top_domain.instance_id=='observed-instance' for a in actions)


@pytest.mark.parametrize('field,value',[
    (None,None),('success',True),('outcome','CARRY_FAULT'),('motion_terminal',False),
    ('may_have_payload',True),('reason','CONTROLLER_TIMEOUT')])
def test_preseal_replan_refuses_uncertain_or_carrying_results(field,value):
    module=driver_module()
    fields=dict(success=False,outcome='STOPPED',motion_terminal=True,
                may_have_payload=False,reason='BOUND_NATIVE_ADMISSION_REQUIRED')
    if field:fields[field]=value
    assert module.can_reprepare_before_pick(SimpleNamespace(**fields)) is (field is None)


@pytest.mark.parametrize('failure',[False,True])
def test_return_view_includes_actual_unknown_and_occupied_o_until_terminal(tmp_path,monkeypatch,failure):
    from test_joint_operation_observer import configuration,snapshot
    from moveit_msgs.msg import PlanningScene,CollisionObject
    module=driver_module();config,_,_=configuration(tmp_path)
    states=[1]*64;states[0]=2;states[63]=0
    captured=snapshot(config,states);effects=[]
    baseline=PlanningScene();baseline.world.collision_objects=[CollisionObject(id='unrelated-static')]
    def call(client,request,name):
        if client=='validity':return SimpleNamespace(epoch=1)
        assert client=='apply'
        effects.append(request.scene)
        return SimpleNamespace(success=True)
    def observe(name,**kwargs):
        assert len(effects)==1
        assert len(effects[0].world.collision_objects)==3
        assert all(o.operation==CollisionObject.ADD for o in effects[0].world.collision_objects)
        if failure:raise TimeoutError('unresolved motion')
    monkeypatch.setattr(module,'load_scene_tf_config',lambda _:None)
    monkeypatch.setattr(module,'world_transform',lambda *args:((0.,0.,0.),(0.,0.,0.)))
    probe=SimpleNamespace(validity='validity',apply_scene='apply',call=call,
        map_port=SimpleNamespace(capture=lambda **kwargs:captured),
        launch={'scene_revision':'scene','model_sha256':'model',
            'resolved':{'scene_tf_config':'site','observe_pose_name':'pickup'},
            'collision_policy':{'collision_margin_m':.02,'vertical_collision_margin_m':0.}},
        read_scene=lambda _:SimpleNamespace(scene=baseline),observe_pose=observe)
    probe.map_session=session_fixture(probe)
    from luggage_msgs.msg import JointOperationPlanV2
    plan=JointOperationPlanV2()
    plan.predicted_attachment.measured_dimensions_wdh=[.2,.3,.4]
    if failure:
        with pytest.raises(TimeoutError):module.OperationSimDriver.return_to_pick_observation(probe,plan)
        assert len(effects)==1
    else:
        module.OperationSimDriver.return_to_pick_observation(probe,plan)
        assert len(effects)==2
        assert {o.id for o in effects[0].world.collision_objects}=={o.id for o in effects[1].world.collision_objects}
        assert all(o.operation==CollisionObject.REMOVE for o in effects[1].world.collision_objects)
    assert [o.id for o in baseline.world.collision_objects]==['unrelated-static']


@pytest.mark.parametrize('require_uld',[False,True])
def test_pickup_view_does_not_require_an_unrelated_uld_hit(tmp_path,monkeypatch,require_uld):
    module=driver_module()
    poses=tmp_path/'poses.yaml'
    poses.write_text('poses:\n  pickup:\n    valid: true\n    values: [0, 0, 0, 0, 0, 0]\n')
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    terminal=module.MoveGroup.Impl.GetResultService.Response(status=4)
    terminal.result.error_code.val=1
    probe=SimpleNamespace(uld_guard=None,launch={'resolved':{'robot_poses_config':str(poses)}},extra_views={},
        move='move',validity='validity',images={},joint=JointState(),
        read_scene=lambda _:None,record=lambda *a:None,
        action=lambda *a,**kw:terminal,
        call=lambda *a:SimpleNamespace(last_integrated_stamp_ns=0))
    probe.map_session=session_fixture(probe)
    if require_uld:
        with pytest.raises(RuntimeError,match='NO_INTEGRATED_SENSOR_VIEW'):
            module.OperationSimDriver.observe_pose(probe,'pickup',require_uld_observation=True)
    else:
        module.OperationSimDriver.observe_pose(probe,'pickup',require_uld_observation=False)


@pytest.mark.parametrize('reason,expected',[
    ('EXECUTE:CARRY_FAULT:CURRENT_SOURCE_REFUSED',['trigger',25.,'close']),
    ('EXECUTE:STOPPED:BOUND_NATIVE_ADMISSION_REQUIRED',['trigger',25.,'close']),
    ('EXECUTE:STOPPED:CONTROLLER_TIMEOUT',['trigger',25.,'close']),
    ('INSUFFICIENT_OBSERVATION:NO_OBSERVED_MAP',['trigger',25.,'close']),
    ('PREPARE:SEARCH_INCOMPLETE',['trigger',25.,'close'])])
def test_terminal_refusal_capture_runs_at_outer_operation_boundary(monkeypatch,reason,expected):
    module=driver_module();events=[]
    monkeypatch.setattr(module.time,'sleep',events.append)
    def fail():raise RuntimeError(reason)
    probe=SimpleNamespace(args=SimpleNamespace(failure_hold_s=25.),readiness=fail,
        stage=lambda name,fn:fn(),failure_capture=SimpleNamespace(
            trigger=lambda:events.append('trigger'),close=lambda:events.append('close')),
        sensor_diagnostics={},domain=None,images={},joint=None,flush=lambda **kwargs:None,
        capture_failure_state=lambda:events.append('snapshot'),
        hold_failure_capture=lambda:(events.append(25.) or dict(complete=True)))
    assert module.OperationSimDriver.run(capture_host(module,probe))==1
    assert events==expected+['snapshot']


def test_observed_only_qualification_failure_holds_without_starting_cycle(tmp_path,monkeypatch):
    from test_operation_initialization import host
    from luggage_sim_runtime.operation_initialization import InitializationContext
    module=driver_module()
    probe,_,events=host()
    probe.args.start=True
    probe.args.views=None
    probe.args.failure_hold_s=25.
    probe.extra_views={}
    probe.launch['resolved']['observe_pose_name']='pickup'
    poses=tmp_path/'startup.yaml'
    poses.write_text('poses:\n  portal_observe_sim:\n    valid: true\n    values: [0, 0, 0, 0, 0, 0]\n')
    probe.launch['resolved']['robot_poses_config']=str(poses)
    probe.stages=[]
    probe.sensor_diagnostics={}
    probe.domain=probe.joint=None
    probe.images={}
    probe.readiness=lambda:None
    probe.observe_pose=lambda name,**kw:events.append((name,kw))
    probe.hold_failure_capture=lambda:(events.append(('hold',25.)) or dict(complete=True))
    probe.failure_capture=SimpleNamespace(dropped=0,
        trigger=lambda:events.append('trigger'),close=lambda:events.append('close'))
    probe.capture_failure_state=lambda:[]
    outputs=[]
    probe.flush=lambda **kw:outputs.append(kw)
    probe.stage=lambda name,fn,**kw:module.OperationSimDriver.stage(probe,name,fn,**kw)
    monkeypatch.setattr(module.time,'sleep',lambda seconds:events.append(('hold',seconds)))
    def unexpected_cycle(*a,**kw):
        pytest.fail('observation qualification must stop before prepare/execute')
    monkeypatch.setattr(module,'run_observed_cycle',unexpected_cycle)
    assert module.OperationSimDriver.run(capture_host(module,probe))==1
    startup = events[0][1].pop('startup')
    assert isinstance(startup, module.ObservedStartup)
    assert events[1][1].pop('startup') is startup
    assert events==[('uld_aperture_aim',{'protect_unknown_interior':True,
                                      'initialization':InitializationContext(1)}),
                    ('pickup',{'require_uld_observation':False,'protect_unknown_interior':True}),
                    'trigger',('hold',25.),'close']
    assert outputs[-1]['reason']=='RuntimeError:INSUFFICIENT_OBSERVATION:NO_OBSERVED_MAP'
    assert outputs[-1]['outcome']=='INCOMPLETE'
    assert [row['stage'] for row in probe.stages][-2:]==[
        'qualify_initial_observation','failure_stationary_capture']


def test_late_evidence_flush_preserves_terminal_outcome(tmp_path):
    import threading
    module=driver_module()
    owner=SimpleNamespace(_record_lock=threading.RLock(),folder=tmp_path,records=[],stages=[],completed_boxes=[])
    module.OperationSimDriver.flush(owner,outcome='INCOMPLETE',reason='captured_failure')
    owner.records.append(dict(file='late_lease_release',bytes=12))
    module.OperationSimDriver.flush(owner)
    result=json.loads((tmp_path/'manifest.json').read_text())
    assert result['outcome']=='INCOMPLETE' and result['reason']=='captured_failure'
    assert result['records'][0]['file']=='late_lease_release'


def test_operation_source_capture_starts_with_first_action_feedback():
    module=driver_module();events=[]
    handle=SimpleNamespace(accepted=True,get_result_async=lambda:'terminal')
    def send(goal,**options):
        callback=options['feedback_callback']
        callback(SimpleNamespace(feedback=SimpleNamespace(next_leg_index=0,stage="PREPARE")))
        return handle
    probe=SimpleNamespace(args=SimpleNamespace(capture_operation=True),
        failure_capture=SimpleNamespace(trigger=lambda:events.append('operation_capture')),
        record=lambda *a:None,future=lambda value,*a:value)
    client=SimpleNamespace(wait_for_server=lambda **k:True,send_goal_async=send)
    assert module.OperationSimDriver.action(capture_host(module,probe),client,object(),'execute',10.)=='terminal'
    assert events==['operation_capture']


@pytest.mark.parametrize('budget,admitted',[(200.,False),(273.,False),(300.,True),(600.,True)])
def test_explicit_budget_cannot_be_shorter_than_retained_motion(budget,admitted,monkeypatch):
    from luggage_msgs.msg import JointOperationPlanV2,JointOperationLegV2
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    module=driver_module();plan=JointOperationPlanV2();events=[]
    monkeypatch.setattr('luggage_sim_runtime.operation_skip.time.monotonic',lambda:1.)
    for seconds in (10,3,3,253,2,2):
        leg=JointOperationLegV2();leg.trajectory.trajectory.points=[
            JointTrajectoryPoint(time_from_start=Duration(sec=seconds))];plan.legs.append(leg)
    owner=SimpleNamespace(uld_guard=None,launch={'resolved':{'operation_execution_budget_s':budget}},
        record=lambda *args:events.append(('evidence',args)),execute='execute',
        action=lambda client,goal,name,timeout,**kw:events.append(('motion',goal,timeout,kw)))
    args=(owner,plan,DetectedLuggage(),SuctionTopDomainV2(),'execute')
    if admitted:
        module.OperationSimDriver.execute_prepared(*args)
        assert events[-1][0]=='motion' and events[-1][1].budget_s==budget
        assert events[-1][2]==budget+10.
        assert events[-1][3]['deadline']==1.+budget
        evidence=json.loads(events[0][1][1]);assert evidence['trajectory_time_s']==273.
    else:
        with pytest.raises(ValueError,match='TRAJECTORY_TIME_EXCEEDS'):
            module.OperationSimDriver.execute_prepared(*args)
        assert not events


def test_failure_scene_error_preserves_cause_and_still_captures_latest_o():
    module=driver_module();events=[]
    def scene(name):raise TimeoutError('scene_unavailable')
    def capture(**kwargs):
        assert kwargs['expected_epoch']==4
        events.append('latest_o')
        return {'purpose':'diagnostic_only'}
    owner=SimpleNamespace(read_scene=scene,map_port=SimpleNamespace(capture_diagnostics=capture),
        launch={'scene_revision':'frozen'},validity='validity',
        call=lambda *args:SimpleNamespace(epoch=4),record=lambda *args:events.append(args))
    owner.map_session=session_fixture(owner)
    failures=module.OperationSimDriver.capture_failure_state(owner)
    assert failures==['planning_scene'] and events[-2]=='latest_o'
    assert json.loads(events[-1][1])=={'purpose':'diagnostic_only'}
    assert 'scene_unavailable' in events[0][1].decode()


@pytest.mark.parametrize('changed_epoch,resource_stop',[(False,False),(True,False),(False,True)])
@pytest.mark.parametrize('count',[3,4,64])
def test_three_cycles_keep_observed_map_and_finalize_before_next_spawn(tmp_path,monkeypatch,changed_epoch,resource_stop,count):
    module=driver_module()
    from test_joint_operation_observer import configuration
    from luggage_msgs.msg import JointOperationPlanV2
    config,geometry,config_file=configuration(tmp_path)
    events=[];outputs=[]
    def call(client,request,name,*args):
        events.append(client)
        if client=='validity':return SimpleNamespace(epoch=1)
        if client=='initialize':return SimpleNamespace(status='OK')
        return mujoco_pickup_call(probe.current_arrival_index, client, request)
    def cycle(driver,*,task_mode,prefix):
        record_mujoco_spawn(driver)
        index=len(outputs);events.append(('cycle',task_mode))
        result=SimpleNamespace(final_map_source=SimpleNamespace(epoch=3 if changed_epoch and index else 2,map_revision=10+index))
        outputs.append(result)
        if resource_stop and index==0:
            (tmp_path/'metrics').mkdir()
            (tmp_path/'metrics/boundary_stop.json').write_text('{"reason":"CAPACITY_RESOURCE_LIMIT"}')
        return measured_plan('plan'+str(index)),result
    monkeypatch.setattr(module,'run_observed_cycle',cycle)
    probe=SimpleNamespace(args=SimpleNamespace(run_dir=str(tmp_path/'runtime'),start=True,views=None,three_box=count==3,
        map_initialization='declared-empty',box_count=1 if count==3 else count,failure_hold_s=0.),
        failure_capture=None,extra_views={},folder=tmp_path,completed_boxes=[],stages=[],
        launch={'resolved':{'observe_pose_name':'pickup'},'map_owner':{'geometry_file':str(geometry),'config_file':str(config_file)}},
        validity='validity',initialize='initialize',finalize='finalize',call=call,readiness=lambda:None,
        observe_pose=lambda *a,**k:None,stage=lambda name,f:f(),rotate_capture=lambda:events.append('rotate'),
        return_to_pick_observation=lambda plan,**kw:events.append(('return',kw['pickup_present'])),
        flush=lambda **kw:events.append(('flush',kw)),capture_failure_state=lambda:[],
        sensor_diagnostics={},domain=None,images={},joint=None)
    probe.map_session=session_fixture(probe)
    assert module.OperationSimDriver.run(capture_host(module,probe))==(1 if changed_epoch or resource_stop else 0)
    assert events.count('initialize')==1
    if resource_stop:
        assert len(outputs)==len(probe.completed_boxes)==1
        assert events.count('finalize')==events.count(('return',False))==1
        assert probe.cycles[0]['status']=='complete'
        assert events[-1][1]['stop_classification']=='resource_limit'
        assert len(probe.resource_records)==1
    elif changed_epoch:
        assert len(outputs)==2 and events[-1][1]['outcome']=='INCOMPLETE'
    else:
        assert [x for x in events if isinstance(x,tuple) and x[0]=='cycle']==[('cycle',None)]*count
        assert events.count('finalize')==count
        assert events.count(('return',False))==count
        assert len(probe.cycles)==count
        assert all(row['status']=='complete' and row['placed'] for row in probe.cycles)
        assert events[-1][1]['outcome']==('THREE_BOX_PASS' if count==3 else 'BOX_LIMIT_REACHED')
        assert events[-1][1]['stop_classification']=='experiment_limit'


def test_task_intent_uses_one_observation_and_server_placement_ownership(monkeypatch,tmp_path):
    module=driver_module()
    from luggage_planning.placement_prior.contracts import Transform
    domain=SuctionTopDomainV2(box_wdh=[.21,.11,.12]);detection=DetectedLuggage(id='measured')
    acquisitions=[]
    def observe(*a,**kw):acquisitions.append(1);return detection,domain
    monkeypatch.setattr('luggage_sim_runtime.operation_pickup.wait_observed_detection',observe)
    lease=GetSnapshot.Response(status='OK',handle='pinned');lease.identity.epoch=2;lease.identity.map_revision=5
    lease.validity.epoch=2;lease.validity.generation=4;lease.validity.state='VALID'
    requests=[]
    def call(client,request,name,**kwargs):
        if client=='validity':return GetValidity.Response(epoch=2)
        if client=='snapshot':return lease
        if client=='release':requests.append('released');return ReleaseSnapshot.Response(status='OK')
        raise AssertionError(client)
    def prepare(actual,observed,identity,*,task_mode,deadline=None):
        assert actual is detection and observed is domain
        assert task_mode=='stack' and identity.map_revision==5
        from luggage_planning.joint_operation.pickup_recovery import PickupPreparationAttempt
        response=PrepareJointOperationV2.Response(success=True)
        response.plan.request_id='single_measured_submission'
        return PickupPreparationAttempt(PrepareJointOperationV2.Request(),response,actual,observed)
    probe=SimpleNamespace(detect='detect',domain=domain,images={},validity='validity',snapshot='snapshot',
        release_snapshot='release',record=lambda *a:None,call=call,pickup_capture=None,pickup_task_id='test-task')
    probe.map_session=session_fixture(probe)
    probe.pickup_preparation=module.ObservedPickupPreparation(probe)
    probe.pickup_preparation.prepare_from_observation=prepare
    plan,actual,observed=module.OperationSimDriver.plan(probe,task_mode='stack')
    assert plan.request_id=='single_measured_submission' and actual is detection and observed is domain
    assert acquisitions==[1] and requests==['released']


@pytest.mark.parametrize('motion_terminal,may_have_payload',[(False,False),(True,True)])
def test_execute_stage_preserves_invalid_success_payload_for_cycle_owner(motion_terminal,may_have_payload):
    from luggage_sim_runtime.operation_cycle import execute_result_failure
    module=driver_module()
    response=SimpleNamespace(result=SimpleNamespace(success=True,
        motion_terminal=motion_terminal,may_have_payload=may_have_payload))
    journal=[]
    probe=SimpleNamespace(stages=[],flush=lambda:journal.append([dict(r) for r in probe.stages]))
    assert module.OperationSimDriver.stage(probe,'box2_execute',lambda:response,
        result_failure=execute_result_failure) is response
    assert journal[-1][0]['outcome']=='refused'
    assert journal[-1][0]['reason']=='COMPLETED_OPERATION_NOT_TERMINAL_AND_EMPTY'
    assert journal[-1][0]['elapsed_s']>=0


def test_stage_exception_still_propagates_and_flushes_refusal():
    module=driver_module();journal=[]
    probe=SimpleNamespace(stages=[],flush=lambda:journal.append([dict(r) for r in probe.stages]))
    def fail():raise TimeoutError('ACTION_TIMEOUT')
    with pytest.raises(TimeoutError,match='ACTION_TIMEOUT'):
        module.OperationSimDriver.stage(probe,'execute',fail)
    assert journal[-1][0]['outcome']=='refused'
    assert journal[-1][0]['reason']=='TimeoutError:ACTION_TIMEOUT'


def test_failed_collector_close_closes_other_owner_and_preserves_product_error():
    module=driver_module();events=[];outputs=[]
    def product_failure():raise RuntimeError('PREPARE:SEARCH_INCOMPLETE')
    def failed_close():
        events.append('terminal_close')
        raise OSError('controlled terminal summary failure')
    probe=SimpleNamespace(args=SimpleNamespace(failure_hold_s=25.),readiness=product_failure,
        stage=lambda name,fn:fn(),failure_capture=SimpleNamespace(dropped=0,
            trigger=lambda:events.append('trigger'),close=failed_close),
        _operation_capture=SimpleNamespace(dropped=0,close=lambda:events.append('operation_close')),
        sensor_diagnostics={},domain=None,images={},joint=None,
        flush=lambda **kwargs:outputs.append(kwargs),capture_failure_state=lambda:[],
        hold_failure_capture=lambda:dict(complete=True))
    assert module.OperationSimDriver.run(capture_host(module,probe))==1
    assert events==['trigger','terminal_close','operation_close']
    assert outputs[-1]['reason']=='RuntimeError:PREPARE:SEARCH_INCOMPLETE'
    assert not outputs[-1]['capture_complete']
    assert any('observer_close_error:OSError:controlled terminal summary failure' in reason
               for reason in outputs[-1]['latest_boundary_capture_errors'])


@pytest.mark.parametrize('truth,expected', [('0', 90.), ('1', 300.)])
def test_observe_pose_timeout_scales_only_under_sim_pickup_truth(monkeypatch, truth, expected):
    module = driver_module()
    seen = []
    monkeypatch.setenv('ELFIN_SIM_PICKUP_TRUTH', truth)
    monkeypatch.setattr(module, 'site_view', lambda launch, extra, name: {'values': [0.] * 6})
    monkeypatch.setattr(module, 'execute_observation_goal',
                        lambda host, goal, name, *, timeout: seen.append(timeout))
    monkeypatch.setattr(module.time, 'sleep', lambda _: None)
    host = SimpleNamespace(
        launch={'resolved': {'observe_pose_name': 'pickup'}}, extra_views={},
        read_scene=lambda *a, **k: SimpleNamespace(scene=SimpleNamespace()),
        map_session=SimpleNamespace(validity=lambda **k: SimpleNamespace(last_integrated_stamp_ns=1)),
        images={}, joint=None, record=lambda *a, **k: None)
    module.OperationSimDriver.observe_pose(host, 'pickup', require_uld_observation=False)
    assert seen == [expected]
