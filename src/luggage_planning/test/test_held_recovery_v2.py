"""Actual V2 action adapter, measured attachment provider and carry watchdog."""
from dataclasses import replace
import threading
import time
from types import SimpleNamespace as NS

import pytest
from luggage_msgs.action import RecoverHeldPayloadV2
from luggage_msgs.msg import ExecutorStopStateV1, VacuumIoV2
from luggage_msgs.srv import RemovePickupBoxV1
from moveit_msgs.msg import PlanningScene

from luggage_planning.attachment.attachment_provider import MeasuredAttachmentProvider, MeasuredPose
from luggage_planning.joint_operation.attachment import QualifiedOperationAttachment
from luggage_planning.joint_operation.held_recovery_v2 import HeldRecoveryV2Execution, original_owner_token
from luggage_planning.joint_operation.payload_watchdog import PayloadWatchdog
from luggage_planning.joint_operation.recovery_clearance import PickupClearance
from luggage_planning.joint_operation.recovery_hold import PhysicalHold
from luggage_planning.joint_operation.recovery_ports import IndependentRecoveryPorts
from luggage_planning.joint_operation.runtime import OperationJournal
from luggage_planning.joint_operation.safe_skip import RecoveryReceipt
from luggage_planning.motion.motion_ownership import MotionOwnership
from luggage_planning.planning_contract.reasons import Reason
from luggage_planning.planning_contract.stationary_attachment import (
    StationaryAttachmentEvidence, measured_pose_digest)
from test_operation_runtime_maps import runtime_map, g_case
from test_joint_operation_contracts import example_plan, seal_operation_plan


class Area:
    provider_id = 'interlocked-area-scanner'
    independent_area_sensor = True
    held = True
    status = 'CLEAR'
    age = 0

    def __init__(self, clock):
        self.clock = clock

    def continuously_interlocked(self, authorization, arrival):
        return self.held and authorization == 'hold-1' and arrival == 'arrival'

    def read(self, authorization, arrival):
        return PickupClearance('pickup_platform', arrival, self.clock()-self.age, self.provider_id,
                               1., self.status, self.held, 'a'*64)


def measured(plan, reading, now_ns):
    identity, geometry = plan.identity, plan.predicted_attachment
    provider = MeasuredAttachmentProvider(identity.scene_revision, identity.model_sha256,
                                           max_age_ns=3_000_000_000)
    box = MeasuredPose('world', plan.world_from_pick_box.translation,
        plan.world_from_pick_box.quaternion_xyzw, identity.observation_stamp_ns)
    tcp = MeasuredPose('suction_contact_frame', plan.world_from_pick_tool.translation,
        plan.world_from_pick_tool.quaternion_xyzw, reading.stamp_ns)
    e = StationaryAttachmentEvidence(identity.request_id, identity.box_id, identity.generation,
        identity.scene_revision, box.stamp_ns, tcp.stamp_ns, measured_pose_digest(box),
        measured_pose_digest(tcp), 'a'*64, 'b'*64, 'c'*64, 'd'*64, geometry.digest())
    record = provider.record_stationary_attachment(identity.request_id, box, tcp, evidence=e,
        conservative_geometry=geometry, now_ns=now_ns, cycle_id=identity.request_id)
    actual = QualifiedOperationAttachment(record, geometry, identity.generation, e)
    hold = PhysicalHold.freeze(plan, actual, 'fixture', reading, now_ns, 60.)
    return provider, actual, hold


def goal_for(session, plan):
    return RecoverHeldPayloadV2.Goal(request_id='return-1', arrival_id='arrival', pickup_task_id='task',
        failed_request_id=plan.identity.request_id, failed_plan_digest=plan.plan_digest,
        original_owner_token=original_owner_token(session, plan, 'arrival'), recovery_budget_s=30.,
        pickup_clear_authorization_id='hold-1', reason='operator authorized')


def retain(p, plan):
    p.session = p.owner.begin('complete_joint_operation', request_key=p.handle)
    p.machine = NS(plan=plan, may_have_payload=True)
    p.operation_deadline = time.monotonic()-1
    p.journal.write(dict(stage='CARRY_FAULT', reason='DEADLINE', may_have_payload=True,
        plan_digest=plan.plan_digest, arrival_id='arrival', request_id=plan.identity.request_id,
        owner_token=original_owner_token(p.session, plan, 'arrival')))
    return goal_for(p.session, plan)


@pytest.fixture
def case(tmp_path, monkeypatch):
    raw = example_plan()
    plan = seal_operation_plan(replace(raw, identity=replace(raw.identity, observation_stamp_ns=10**9)))
    now = [2_000_000_000]
    clock = lambda: now[0]
    area = Area(clock)
    effects = []
    watchdog = PayloadWatchdog(lambda: effects.append('stop'), clock_ns=clock, monotonic_ns=clock)

    def publish(high, valid=True):
        now[0] += 25_000_000
        msg = VacuumIoV2(source_instance='fixture', sequence=watchdog.sequence+1,
                         valid=valid, di0=int(high), do0=int(high))
        msg.stamp.sec, msg.stamp.nanosec = divmod(clock(), 10**9)
        watchdog.update(msg)

    for _ in range(3):
        publish(True)
    watchdog.arm('req', 'carry', 'fixture')
    provider, actual, hold = measured(plan, watchdog.reading('req'), clock())
    p = NS(node=NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=clock()))),
        watchdog=watchdog, interlocked=watchdog.check, owner=MotionOwnership(), handle=object(),
        _active=threading.Lock(), _restored_unresolved=False, _uncertain=False,
        journal=OperationJournal(tmp_path/'journal.json', capacity=16), evidence_root=tmp_path,
        pending_motion_command=None, record=lambda *args: None, pickup_view=NS(owns_session=False),
        motion=NS(confirm_stationary=lambda *args: effects.append('stationary'),
                  cancel=lambda: None, poll_terminal=lambda: None))
    goal = retain(p, plan)
    handle = NS(request=goal, is_cancel_requested=False, publish_feedback=lambda x: None,
                abort=lambda: None, succeed=lambda: None)
    p.skip_box = NS(owns_session=False, feeder=NS(service_is_ready=lambda: True),
                    feeder_type=RemovePickupBoxV1)
    scene = PlanningScene()

    def call(client, request, deadline, name):
        effects.append(name)
        assert request.expected_box_id == 'arrival' and request.owner_token == goal.original_owner_token
        return RemovePickupBoxV1.Response(success=True, pickup_clear_confirmed=True, arrival_id='arrival',
                                           removed_box_id='arrival', receipt_id='removed')

    p.ports = base = NS(observation=NS(domain=NS(instance_id='arrival')), plan=plan, provider=provider, actual=actual, geometry=actual.geometry,
        physical_hold=hold, released=False, recovery_release=False, require_recovery_calibration=lambda: None,
        static_world=NS(box_vertices={'pickup_platform': ()}), joints=lambda: None,
        hardware=NS(recovery_stop=lambda *args: ExecutorStopStateV1(stop_confirmed=True)),
        readonly_unresolved=lambda: False, rpc=NS(unresolved=lambda: False, call=call),
        map_port=NS(max_age_ms=12345), map_age_limit_ms=1000, pickup_id='pickup_box',
        scene=lambda **kwargs: scene)
    adapter = p.held_recovery = HeldRecoveryV2Execution.__new__(HeldRecoveryV2Execution)
    adapter.parent, adapter.action = p, RecoverHeldPayloadV2
    adapter.clearance_port, adapter.active = area, None
    c = NS(p=p, base=base, area=area, effects=effects, now=now, publish=publish, goal=goal,
           handle=handle, run=lambda: adapter.execute(handle), scene=scene, after=lambda stage: None)

    def recover(self, request, safety):
        assert self.skip.deadline > time.monotonic() > p.operation_deadline
        assert p.session.request_key is handle and base.map_port.max_age_ms == 1000
        for stage in ('plan', 'return_lower', 'release'):
            self.gate(stage)
            effects.append(stage)
            c.after(stage)
        watchdog.release('req', lambda: NS(success=True))
        for _ in range(3):
            publish(False)
        base.released = base.recovery_release = True
        p.machine.may_have_payload = False
        return RecoveryReceipt(True, 'returned', plan.plan_digest, safety.owner_token,
                               True, True, True, 'returned')

    def init(self, attempt):
        self.skip, self.base, self.parent = attempt, base, p
    monkeypatch.setattr(IndependentRecoveryPorts, '__init__', init)
    monkeypatch.setattr(IndependentRecoveryPorts, 'recover', recover)
    return c


def test_expired_business_window_cannot_renew_v1_but_independent_v2_can_return(case, tmp_path, monkeypatch):
    from test_skip_execution import fixture
    c = case
    # The original provider can expire without invalidating a continuous hold.
    for _ in range(85):
        c.publish(True)
    c.base.provider.expire_stale('req', c.now[0])
    with pytest.raises(ValueError):
        c.base.provider.latest_record('req')
    assert c.base.actual.record.acquisition_stamp_ns == 10**9
    result = c.run()
    assert result.success and result.disposition == 'SKIPPED', result.reason
    assert not result.retained_responsibility and result.pickup_clear_confirmed
    assert c.p.session is None and c.effects.count('feeder_remove') == 1
    v1, p, handle, _, removals, _ = fixture(tmp_path, monkeypatch, held=True)
    p.operation_deadline = .5
    old = v1.execute(handle)
    assert not old.success and 'BUDGET_EXHAUSTED' in old.reason and not removals


@pytest.mark.parametrize('damage', ['operation', 'owner', 'arrival', 'released', 'missing', 'slip',
                                    'budget', 'expired', 'lost', 'unknown', 'stationary', 'stop'])
def test_ineligible_recovery_never_dispatches(case, damage):
    c = case
    def refuse(*args):
        raise ValueError('UNCONFIRMED')
    if damage == 'operation':
        c.goal.failed_request_id = 'other'
    if damage == 'owner':
        c.goal.original_owner_token = 'other'
    if damage == 'arrival':
        c.goal.arrival_id = 'other'
    if damage == 'released':
        c.base.released = True
    if damage == 'missing':
        c.base.actual = None
    if damage == 'slip':
        c.base.provider.invalidate(Reason.STAMP_INVALID, {})
    if damage == 'budget':
        c.goal.recovery_budget_s = 1e-12
    if damage == 'expired':
        c.now[0] += 60_000_000_001
        c.goal.recovery_budget_s = 600.
    if damage in ('lost', 'unknown'):
        c.publish(False, valid=damage != 'unknown')
        c.publish(True)
    if damage == 'stationary':
        c.p.motion.confirm_stationary = refuse
    if damage == 'stop':
        c.base.hardware.recovery_stop = refuse
    result = c.run()
    assert result.disposition in ('FAULT', 'HOLD_REQUIRED') and result.retained_responsibility
    assert 'plan' not in c.effects and c.p.owner.begin('next') is None


def test_hold_deadline_cannot_restart_with_stale_measurements(case):
    hold = case.base.physical_hold
    assert hold.window(time.monotonic(), 600., case.now[0]) <= hold.deadline
    with pytest.raises(ValueError, match='EXPIRED'):
        hold.window(time.monotonic(), 60., hold.expires_ns)
    with pytest.raises(ValueError):
        PhysicalHold.freeze(case.base.plan, case.base.actual, 'fixture', hold.seal, hold.expires_ns, 60.)


def test_current_site_calibration_hash_checked_again_at_recovery(case, tmp_path):
    from luggage_description.runtime_identity import scene_revision_from_path
    from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
    path = tmp_path/'site.yaml'
    path.write_text('calibration: one')
    revision = scene_revision_from_path(path)
    identity = NS(box_id='box', generation=2, scene_revision=revision, model_sha256='model')
    node = NS(hardware_epoch=NS(current=NS(identity=('arrival', 2), scene_revision=revision)),
              get_parameter=lambda k: NS(value=str(path) if k == 'scene_tf_config' else revision))
    ports = NS(observation=case.base.observation, revision=revision, node=node, plan=NS(identity=identity), model=NS(model_sha256='model'))
    case.base.require_recovery_calibration = lambda: OperationRuntimePorts.require_recovery_calibration(ports)
    case.base.require_recovery_calibration()
    path.write_text('calibration: two')
    result = case.run()
    assert 'CALIBRATION' in result.reason and 'plan' not in case.effects


def test_successful_attach_freezes_independent_hold_and_failure_journals_original_owner(case):
    from luggage_msgs.action import ExecuteJointOperationV2
    from luggage_planning.joint_operation.runtime import JointOperationRuntime
    from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts
    c, p, base = case, case.p, case.base
    records = {}
    p.directory = p.evidence_root
    p.record = base.record = lambda name, data: records.update({name: data})
    base.node = p.node
    base.physical_hold = None
    base.watchdog = p.watchdog = PayloadWatchdog(lambda: None, clock_ns=lambda: c.now[0],
                                                  monotonic_ns=lambda: c.now[0])
    p.interlocked = p.watchdog.check
    for seq in range(1, 4):
        msg = VacuumIoV2(source_instance='fixture', sequence=seq, valid=True, di0=1, do0=1)
        stamp = c.now[0] - (3-seq)*25_000_000
        msg.stamp.sec, msg.stamp.nanosec = divmod(stamp, 10**9)
        p.watchdog.update(msg)
    base.hold_limit_s = 20.
    base.hardware.profile = NS(controller_session='fixture')
    base.vacuum_client = object()
    base.vacuum_request = lambda enable: NS(enable=enable)
    base.rpc.call = lambda *args: NS(success=True)
    base.attachment = NS(qualify=lambda *args, **kwargs: base.actual)
    base.detection = object()
    base.apply_phase = lambda *args: None
    base.deadline, base.cancelled = time.monotonic()+.01, lambda: False
    assert OperationRuntimePorts.attach(base) is base.actual
    assert base.physical_hold.evidence == base.actual.evidence
    assert base.physical_hold.expires_ns == 22_025_000_000
    assert base.physical_hold.deadline > base.deadline
    p._active.acquire()
    handle = NS(request=NS(plan=base.plan), is_cancel_requested=False, abort=lambda: None)
    result = ExecuteJointOperationV2.Result(outcome='CARRY_FAULT', reason='DEADLINE', motion_terminal=True)
    JointOperationRuntime.finish_action(p, handle, result, base.plan)
    assert p.journal.value['active']['owner_token'] == c.goal.original_owner_token
    assert p.journal.value['active']['arrival_id'] == 'arrival'
    assert b'DEADLINE' in records['failed_hold_io.json'] and b'fixture' in records['failed_hold_io.json']
    assert 'recovery_hold.json' in records


def test_v2_recaptures_new_complete_map_without_original_issuance_or_contact_window(runtime_map):
    from luggage_perception.occupancy_map_store import MapUpdate, UpdateKind
    fixture, base = runtime_map
    fixture.clock.now += 1
    update = MapUpdate(operation_id='new-cargo', kind=UpdateKind.INTEGRATE_VIEW,
        geometry_hash=fixture.store.mapper.geometry_hash, settled=True, schema_version=1,
        points=[(.15, .15, .3)], origin=(.8, 0., .3), acquisition_stamp_ns=fixture.clock.now,
        stamp_key=divmod(fixture.clock.now, 10**9))
    assert fixture.store.apply_update(update).accepted
    base.require_recovery_calibration = lambda: None
    base.check_issued = base.observation_current = lambda *args: pytest.fail('business authority reused')
    recovery = IndependentRecoveryPorts.__new__(IndependentRecoveryPorts)
    recovery.base = base
    recovery.skip = NS(held_geometry=lambda: 'frozen')
    recovery.capture()
    assert base.snapshot.map_revision > base.plan.identity.map_revision
    assert base.last_map.volume.states == bytes(fixture.store.mapper._grid)
    assert recovery.source_current(base.snapshot, 'frozen')
