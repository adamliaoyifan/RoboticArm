"""Entry policy reaches the real driver gate, with no ROS executor or robot."""
from dataclasses import asdict, replace
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from luggage_sim_runtime.entry_survey import EntrySurveySettings
from luggage_sim_runtime.operation_entry_survey import validate_entry_survey_options, EntrySurveyPorts
from test_entry_survey import integrated_receipt, snapshot
from test_operation_sim_driver import driver_module
from test_pickup_protocol import bind_mujoco_pickup, mujoco_pickup_call, record_mujoco_spawn


def survey_validity(**fields):
    return NS(geometry_hash='hull', config_digest='a'*64, clock_domain='ros', **fields)


def driver_fixture(tmp_path, *, known=True, only=True):
    module = driver_module()
    config = tmp_path/'survey.json'
    config.write_text(json.dumps(asdict(EntrySurveySettings())))
    validity = survey_validity(state='BUILDING', epoch=1, generation=1, observed_revision=0, last_integrated_stamp_ns=0)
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
    bind_mujoco_pickup(host)
    host.finalize = 'finalize'
    host.call = lambda client, request, *args: mujoco_pickup_call(host.current_arrival_index, client, request)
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
    assert ('record', 'entry_survey_integrated_receipt') not in events


@pytest.mark.parametrize('failure', [None,'return','rotation','close'])
def test_two_cycles_keep_terminal_ring_live_and_journal_capture_failures(tmp_path, monkeypatch, failure):
    import threading
    from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
    from luggage_msgs.msg import JointOperationPlanV2
    module, host, events=driver_fixture(tmp_path,only=False)
    host.args.box_count=2
    host.args.capture_operation=False
    host.completed_boxes=[];host.stages=[]
    host.pickup_capture=None;host._capture_number=1
    host._operation_capture=None;host._capture_lock=threading.Lock();host._static_tf_blocks={}
    host.failure_capture=ObserverFailureCapture(tmp_path/'initial')
    host.stage=lambda name,fn:module.OperationSimDriver.stage(host,name,fn)
    for method in ('close_captures','require_capture_closure','rotate_capture','trigger_operation_capture'):
        setattr(host,method,lambda *a,_method=method,**kw:getattr(module.OperationSimDriver,_method)(host,*a,**kw))
    attempts=[]
    def feed(second):
        for capture in (host.failure_capture,host._operation_capture):
            if capture is not None:capture.add('/points','PC',b'point',stamp_ns=second*10**9)
    def cycle(*args,**kwargs):
        record_mujoco_spawn(host)
        index=len(attempts)+1;attempts.append(index)
        if (failure=='rotation' and index==1) or (failure=='close' and index==2):
            host.failure_capture.disk_limit=1
        for second in range(11):feed(index*1000+second)
        host.trigger_operation_capture()
        assert host._operation_capture.post_window_s==10.
        for second in range(11,101):feed(index*1000+second)
        from test_operation_sim_driver import measured_plan
        return measured_plan('plan'+str(index),'request'+str(index)),NS(final_map_source=NS(epoch=1,map_revision=index))
    monkeypatch.setattr(module,'run_observed_cycle',cycle)
    def return_ready(*args,**kwargs):
        # Release did not prematurely freeze the late-failure ring.
        assert host.failure_capture.worker is None
        for second in range(101,151):feed(len(attempts)*1000+second)
        if failure=='return':raise RuntimeError('RETURN_FAULT')
    host.return_to_pick_observation=return_ready
    def hold():
        for second in range(151,157):feed(len(attempts)*1000+second)
        return dict(complete=True)
    host.hold_failure_capture=hold
    result=module.OperationSimDriver.run(host)
    terminal=[e[1] for e in events if isinstance(e,tuple) and e[0]=='flush'][-1]
    assert result==(0 if failure is None else 1)
    assert attempts==([1] if failure in ('return','rotation') else [1,2])
    if failure is None:
        assert len(host.completed_boxes)==2 and terminal['capture_complete']
    else:
        expected={'return':'box1_return_pick_ready','rotation':'capture_rotation','close':'capture_close'}[failure]
        assert any(s['stage']==expected and s['outcome']=='refused' for s in host.stages)
        if failure=='rotation':assert len(host.completed_boxes)==1
        if failure=='close':assert len(host.completed_boxes)==2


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
    def cycle(driver, **kwargs):
        record_mujoco_spawn(driver)
        return plan, NS(final_map_source=NS(epoch=1, map_revision=2))
    monkeypatch.setattr(module, 'run_observed_cycle', cycle)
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
    host.map_session.validity=lambda **kw:survey_validity(state='VALID',epoch=1,generation=1,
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
    host.map_session.validity=lambda **kw:survey_validity(state='VALID',epoch=1,generation=1,
        observed_revision=1,last_integrated_stamp_ns=1)
    ports=EntrySurveyPorts(host)
    ports.epoch=1;ports.context=NS(verification=None)
    with pytest.raises(RuntimeError,match='UNEXPECTED_VERIFICATION'):
        ports.capture(float('inf'))


def test_guarded_entry_action_cannot_retry_the_same_target(tmp_path,monkeypatch):
    from test_startup_observation import setup_launch
    from luggage_sim_runtime.entry_survey import EntryViewContext
    module=driver_module()
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    goals=[]
    result=module.MoveGroup.Impl.GetResultService.Response(status=6)
    result.result.error_code.val=-2  # INVALID_MOTION_PLAN used to retry this target
    host=NS(uld_guard=None,launch=setup_launch(tmp_path),extra_views={},images={},joint=None,move='move',
        read_scene=lambda *a,**kw:None,record=lambda *a:None,
        action=lambda client,goal,*a,**kw:(goals.append(goal) or result),
        map_session=NS(validity=lambda **kw:NS(last_integrated_stamp_ns=1)))
    with pytest.raises(RuntimeError,match='OBSERVE_MOVEIT'):
        module.OperationSimDriver.observe_pose(host,'portal_observe_sim',
            initialization=EntryViewContext(1,None,frozenset()),protect_unknown_interior=True)
    assert len(goals)==1


def test_discrete_adapter_joins_owner_receipt_after_arrival(tmp_path):
    import time
    from luggage_sim_runtime.entry_survey import EntryViewContext
    _, host, _ = driver_fixture(tmp_path, known=False)
    before = snapshot((7,), revision=1, stamp_ns=50)
    after = snapshot((7,), revision=2, stamp_ns=200)
    after = replace(after, volume=replace(after.volume, origin_container=(-.1,-.1,.53)))
    reads = []
    host.map_port.capture = lambda **kw: (reads.append(kw), after)[1]
    host.map_session.validity = lambda **kw: survey_validity(state='VALID', epoch=1, generation=1,
        observed_revision=2, last_integrated_stamp_ns=200)
    callbacks = []
    host.create_subscription = lambda cls, topic, callback, qos: callbacks.append(callback)
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    ports.context = NS(verification=None)
    original_receipt = integrated_receipt(after)
    callbacks[0](original_receipt)
    newer = snapshot((7,), revision=3, stamp_ns=300)
    host.sensor_diagnostics['map_receipt'] = integrated_receipt(newer, stamp_ns=300)
    callbacks[0](host.sensor_diagnostics['map_receipt'])
    context = EntryViewContext(1, before, frozenset(), selected='view0', arrival_stamp_ns=100)
    evidence = ports.capture_integrated_view(context, time.monotonic()+1)
    assert evidence.snapshot.source.observed_revision == 2
    assert evidence.receipt.observation_id == 'cloud-2'
    assert evidence.receipt is original_receipt
    assert len(reads) == 1


def test_strict_view_stage_passes_only_with_recorded_leased_receipt(tmp_path):
    import time
    from luggage_sim_runtime.entry_survey import EntryViewContext
    _, host, _ = driver_fixture(tmp_path, known=False)
    before = snapshot((7,), revision=1, stamp_ns=50)
    after = snapshot((7,), revision=2, stamp_ns=200)
    after = replace(after, volume=replace(after.volume, origin_container=(-.1,-.1,.53)))
    receipt = integrated_receipt(after)
    callbacks = []
    host.create_subscription = lambda cls, topic, callback, qos: callbacks.append(callback)
    host.get_clock = lambda: NS(now=lambda: NS(nanoseconds=100))
    host.map_session.validity = lambda **kw: survey_validity(state='VALID', epoch=1, generation=1,
        observed_revision=2, last_integrated_stamp_ns=200)
    reads = []
    host.map_port.capture = lambda **kw: (reads.append(kw), after)[1]
    records = []
    host.record = lambda name, message: records.append((name, message))
    def observe(*args, **kwargs):
        kwargs['initialization'].selected = 'view0'
        callbacks[0](receipt)
    host.observe_pose = observe
    def stage(name, callback):
        callback()
        assert name == 'entry_survey_view'
        assert records == [('entry_survey_integrated_receipt', receipt)]
        assert len(reads) == 1
    host.stage = stage
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    ports.context = NS(verification=None)
    context = EntryViewContext(1, before, frozenset())
    ports.observe(context, time.monotonic()+1)
    evidence = ports.capture_integrated_view(context, time.monotonic()+1)
    assert evidence.snapshot is after and evidence.receipt is receipt
    assert len(reads) == 1


def test_strict_view_stage_does_not_pass_without_integrated_evidence(tmp_path):
    import time
    from luggage_sim_runtime.entry_survey import EntryViewContext
    _, host, _ = driver_fixture(tmp_path, known=False)
    host.create_subscription = lambda *args: None
    host.get_clock = lambda: NS(now=lambda: NS(nanoseconds=100))
    host.observe_pose = lambda *args, **kwargs: None
    passed = []
    host.stage = lambda name, callback: (callback(), passed.append(name))
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    context = EntryViewContext(1, snapshot((7,), revision=1), frozenset())
    with pytest.raises(TimeoutError, match='ENTRY_SURVEY_DEADLINE'):
        ports.observe(context, time.monotonic()+.02)
    assert passed == []


def test_discrete_adapter_never_accepts_prearrival_receipt(tmp_path):
    import time
    from luggage_sim_runtime.entry_survey import EntryViewContext
    _, host, _ = driver_fixture(tmp_path, known=False)
    before = snapshot((7,), revision=1, stamp_ns=50)
    after = snapshot((7,), revision=2, stamp_ns=200)
    after = replace(after, volume=replace(after.volume, origin_container=(-.1,-.1,.53)))
    host.map_port.capture = lambda **kw: after
    host.map_session.validity = lambda **kw: survey_validity(state='VALID', epoch=1, generation=1,
        observed_revision=2, last_integrated_stamp_ns=200)
    callbacks = []
    host.create_subscription = lambda cls, topic, callback, qos: callbacks.append(callback)
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    ports.context = NS(verification=None)
    callbacks[0](integrated_receipt(after, stamp_ns=100))
    context = EntryViewContext(1, before, frozenset(), selected='view0', arrival_stamp_ns=100)
    with pytest.raises(TimeoutError, match='ENTRY_SURVEY_DEADLINE'):
        ports.capture_integrated_view(context, time.monotonic()+.02)


def test_discrete_adapter_rechecks_one_old_lease_then_stops(tmp_path):
    import time
    from luggage_sim_runtime.entry_survey import EntryViewContext
    _, host, _ = driver_fixture(tmp_path, known=False)
    before = snapshot((7,), revision=1, stamp_ns=50)
    old = replace(before, volume=replace(before.volume, origin_container=(-.1,-.1,.53)))
    after = snapshot((7,), revision=2, stamp_ns=200)
    after = replace(after, volume=replace(after.volume, origin_container=(-.1,-.1,.53)))
    reads = []
    def capture(**kwargs):
        reads.append(kwargs)
        return old
    host.map_port.capture = capture
    host.map_session.validity = lambda **kw: survey_validity(state='VALID', epoch=1, generation=1,
        observed_revision=2, last_integrated_stamp_ns=200)
    callbacks = []
    host.create_subscription = lambda cls, topic, callback, qos: callbacks.append(callback)
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    ports.context = NS(verification=None)
    callbacks[0](integrated_receipt(after))
    context = EntryViewContext(1, before, frozenset(), selected='view0', arrival_stamp_ns=100)
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_VIEW_RECEIPT_MISSING'):
        ports.capture_integrated_view(context, time.monotonic()+1)
    assert len(reads) == 2


@pytest.mark.parametrize('failure', ['expired', 'twice', 'identity', 'epoch'])
def test_strict_view_reacquires_only_a_lost_page_handle(tmp_path, failure):
    import time
    from luggage_mapping.observer import ObservationPageHandleLost
    from luggage_sim_runtime.entry_survey import EntryViewContext

    _, host, _ = driver_fixture(tmp_path, known=False)
    before = snapshot((7,), revision=1, stamp_ns=50)
    after = snapshot((7,), revision=2, stamp_ns=200)
    after = replace(after, volume=replace(after.volume, origin_container=(-.1,-.1,.53)))
    reads = []

    def capture(**kw):
        reads.append(kw)
        if failure == 'identity':
            raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
        if len(reads) == 1 or failure == 'twice':
            raise ObservationPageHandleLost('INVALID_OR_EXPIRED_HANDLE')
        return after

    host.map_port.capture = capture
    host.map_session.validity = lambda **kw: survey_validity(state='VALID', generation=1,
        epoch=2 if reads and failure == 'epoch' else 1, observed_revision=2,
        last_integrated_stamp_ns=200)
    callbacks = []
    host.create_subscription = lambda cls, topic, callback, qos: callbacks.append(callback)
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    ports.context = NS(verification=None)
    callbacks[0](integrated_receipt(after))
    view = EntryViewContext(1, before, frozenset(), selected='view0', arrival_stamp_ns=100)
    deadline = time.monotonic()+1
    if failure == 'expired':
        evidence = ports.capture_integrated_view(view, deadline)
        assert evidence.snapshot is after and evidence.receipt.observation_id == 'cloud-2'
    else:
        error, reason = {'twice': (ObservationPageHandleLost, 'INVALID_OR_EXPIRED_HANDLE'),
                         'identity': (ValueError, 'MISMATCH'),
                         'epoch': (RuntimeError, 'ENTRY_SURVEY_EPOCH_CHANGED')}[failure]
        with pytest.raises(error, match=reason):
            ports.capture_integrated_view(view, deadline)
    assert len(reads) == (2 if failure in ('twice','expired') else 1)
    assert all(row['deadline'] <= deadline for row in reads)


@pytest.mark.parametrize('damage', [None, 'handle', 'generation', 'map_revision',
    'observed_revision', 'last_integrated_stamp_ns', 'clock', 'expiry', 'final_config'])
def test_strict_view_checks_discarded_lease_across_outer_retry(tmp_path, damage):
    import time
    from concurrent.futures import Future
    from luggage_mapping.observer import ObserverSnapshotPort
    from luggage_sim_runtime.entry_survey import EntryViewContext
    from test_joint_operation_observer import configuration, identity
    from uld_occ_observer.msg import SnapshotIdentity, UpdateReceipt, ValidityStamp
    from uld_occ_observer.srv import (GetSnapshot, GetValidity, ReadCargoGeometry, ReadCells,
                                     ReadSurface, ReleaseSnapshot)

    config, _, _ = configuration(tmp_path)
    source = SnapshotIdentity(**identity(config))
    gets, releases = [], []

    def release(request):
        releases.append(request.handle)
        future = Future()
        future.set_result(ReleaseSnapshot.Response(status='OK'))
        return future

    def validity(stage, **kwargs):
        digest = ('b'*64 if damage == 'final_config' and stage == 'entry_survey_capture_validity'
                  else source.config_digest)
        return GetValidity.Response(state='VALID', epoch=1, generation=2,
            observed_revision=1, last_integrated_stamp_ns=1, geometry_hash=source.geometry_hash,
            config_digest=digest, clock_domain='ros')

    def call(client, request, deadline, stage, **kwargs):
        stamp = ValidityStamp(state='VALID', epoch=1, generation=2)
        if isinstance(request, GetSnapshot.Request):
            gets.append(deadline)
            first = len(gets) == 1
            handle = '1:3' if first or damage == 'handle' else '1:4'
            previous = SnapshotIdentity(**identity(config))
            if first and damage in ('map_revision', 'observed_revision', 'last_integrated_stamp_ns'):
                setattr(previous, damage, getattr(previous, damage)+1)
            if not first and damage == 'generation':
                stamp.generation = 1
            return GetSnapshot.Response(status='OK', identity=previous, validity=stamp, handle=handle,
                age_ns=900_000_000 if first and damage == 'clock' else 10_000_000)
        if len(gets) == 1:
            return ReadCargoGeometry.Response(status='INVALID_OR_EXPIRED_HANDLE',
                geometry_json=['{}'] if damage == 'expiry' else [])
        common = dict(status='OK', identity=source, validity=stamp)
        if isinstance(request, ReadCargoGeometry.Request):
            return ReadCargoGeometry.Response(**common)
        if isinstance(request, ReadSurface.Request):
            return ReadSurface.Response(**common, next_cursor=16, done=True,
                x=list(range(4))*4, y=[i//4 for i in range(16)], active_count=[4]*16,
                known_count=[4]*16, sensor_known_count=[4]*16, has_occupied=[False]*16, top_z=[0.]*16)
        assert isinstance(request, ReadCells.Request)
        return ReadCells.Response(**common, states=bytes([1])*64, evidence_sources=bytes([1])*64,
                                  log_odds=[-1.]*64, next_cursor=64, done=True)

    host = NS(create_client=lambda *args: NS(call_async=release), create_subscription=lambda *args: None,
              launch=dict(scene_revision='scene'), map_session=NS(validity=validity))
    host.map_port = ObserverSnapshotPort(host, configuration=config, call=call)
    ports = EntrySurveyPorts(host, strict_per_view_evidence=True)
    ports.epoch = 1
    ports.context = NS(verification=None)
    ports._remember_receipt(UpdateReceipt(status='INTEGRATED', sensor_id='lidar', observation_id='9',
        input_stamp_ns=source.last_integrated_stamp_ns, identity=source))
    view = EntryViewContext(1, None, frozenset(), selected='view0', arrival_stamp_ns=100)
    deadline = time.monotonic()+2.
    if damage is None:
        assert ports.capture_integrated_view(view, deadline).snapshot.lease_attempts == 2
    elif damage == 'final_config':
        with pytest.raises(RuntimeError, match='ENTRY_SURVEY_VALIDITY_CHANGED'):
            ports.capture_integrated_view(view, deadline)
    else:
        with pytest.raises(ValueError, match='OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH'):
            ports.capture_integrated_view(view, deadline)
    assert gets == [deadline] * (1 if damage == 'expiry' else 2)
    assert len(releases) == len(gets)
