"""Installed native certification and Humble actions with synthetic IO and stop receipts."""
from dataclasses import asdict, replace
import json
import os
import threading
import time
from types import SimpleNamespace

import pytest
from luggage_msgs.msg import ExecutorStopStateV1, VacuumIoV2
from luggage_msgs.srv import AuthorizeHardwareLegV1 as Auth
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message

from luggage_planning.joint_operation.motion import StrictOperationMotionPort
from test_joint_operation_motion_native import controller, invocation
from test_joint_operation_revalidation_native import issued, native_gate

pytestmark = pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_CERTIFIER_EXECUTABLE'),
                                reason='requires installed native service')


def until(predicate, timeout=3.):
    end = time.monotonic()+timeout
    while time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(.005)
    pytest.fail('timed out waiting for ' + str(predicate))


@pytest.fixture
def hardware(native_gate, invocation, monkeypatch):
    gate, c = native_gate, invocation.c
    node = gate.node
    state = SimpleNamespace(sequence=0, high=True, silent=False, grants=[], stops=[],
                            verified=True, goal_id='controller-uuid', success=True)
    io = node.create_publisher(VacuumIoV2, '/vacuum/io_v2', 10)
    stop = node.create_publisher(ExecutorStopStateV1, '/trajectory_executor/stop_state_v1',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def update():
        if not state.silent:
            state.sequence += 1
            io.publish(VacuumIoV2(stamp=node.get_clock().now().to_msg(), source_instance='fixture',
                sequence=state.sequence, valid=True, di0=int(state.high), do0=1))
    timer = node.create_timer(.01, update)
    def authorize(req, reply):
        reply.accepted = True
        reply.authorization_id, reply.controller_session = req.authorization_id, 'fixture'
        reply.profile_digest, reply.backend = 'a'*64, 'waypoint'
        reply.velocity_deg_s, reply.acceleration_deg_s2 = 18., 20.
        reply.goal_id = state.goal_id
        if req.command == req.AUTHORIZE:
            state.grants.append(req)
        elif req.command == req.STOP:
            state.stops.append(req)
            receipt = ExecutorStopStateV1(stamp=node.get_clock().now().to_msg(), source_instance='fixture',
                goal_id=state.goal_id, request_sequence=1, stop_return_code=0 if state.verified else 20018,
                robot_state_valid=True, standstill_confirmed=state.verified, stop_confirmed=state.verified,
                fault_latched=not state.verified)
            stop.publish(receipt)
            c.record('synthetic_stop', serialize_message(receipt))
        elif req.command == req.STATUS:
            reply.succeeded = state.success
        return reply
    service = node.create_service(Auth, '/trajectory_executor/authorize_hardware_leg_v1', authorize)
    lock = threading.Lock()
    port = StrictOperationMotionPort(node, motion_lock=lock, start_tolerance_rad=.01,
        end_tolerance_rad=.01, max_joint_age_ns=10**9, recorder=c.record)
    monkeypatch.setattr(c, 'port', port)
    until(port.client.server_is_ready)
    until(port.hardware.client.service_is_ready)
    until(lambda: port.watchdog.sequence >= 2)
    port.watchdog.arm(invocation.plan.identity.request_id, 'pick_lift', 'fixture')
    c.update(invocation.plan.legs[2].knots[0].positions)
    try:
        yield state, invocation, port, lock
    finally:
        c.state.accept_gate.set()
        c.state.execution_gate.set()
        c.record('hardware_case.json', json.dumps(dict(
            fault=asdict(port.watchdog.fault) if port.watchdog.fault else None,
            lock_retained=lock.locked(), grants=len(state.grants), stops=len(state.stops))).encode())
        node.destroy_timer(timer)
        node.destroy_timer(port._watchdog_timer)
        node.destroy_subscription(port._vacuum_subscription)
        node.destroy_subscription(port.hardware._subscription)
        node.destroy_subscription(port._status_subscription)
        node.destroy_client(port.hardware.client)
        node.destroy_service(service)
        node.destroy_publisher(io)
        node.destroy_publisher(stop)
        port.client.destroy()


def test_one_grant_precedes_actual_original_action(hardware):
    from elfin_trajectory_executor.hardware_authorization import trajectory_digest
    state, f, port, lock = hardware
    result = f.run()
    assert result.success and not lock.locked() and len(state.grants) == 1
    grant, goal = state.grants[0], f.c.state.goals[-1]
    assert grant.trajectory_digest == trajectory_digest(goal.trajectory.joint_trajectory)
    assert grant.request_id == f.plan.identity.request_id and grant.plan_digest == f.plan.plan_digest
    assert grant.leg_index == 2 and grant.leg_name == 'pick_lift'
    assert grant.profile_digest == 'a'*64 and grant.controller_session == 'fixture'


@pytest.mark.parametrize('mode', ['dropped', 'silent', 'late_accept', 'delayed_terminal'])
def test_loss_stops_and_keeps_ownership(hardware, mode):
    state, f, port, lock = hardware
    c = f.c
    c.state.mode = 'hold'
    c.state.hold_timeout = 15.
    if mode == 'late_accept':
        c.state.accept_gate.clear()
    before, cancels = len(c.state.goals), len(c.state.cancelled)
    outputs = []
    worker = threading.Thread(target=lambda: outputs.append(f.run()))
    worker.start()
    until(lambda: len(c.state.goals) > before)
    if mode != 'late_accept':
        until(lambda: port._active.handle is not None)
    if mode == 'silent':
        state.silent = True
    else:
        state.high = False
    worker.join(timeout=2.)
    assert outputs and not outputs[0].terminal and not outputs[0].success
    assert port.watchdog.phase == 'CARRY_FAULT' and lock.locked()
    until(lambda: state.stops)
    c.state.accept_gate.set()
    until(lambda: len(c.state.cancelled) > cancels)
    assert len(state.stops) == 1 and state.stops[0].authorization_id == state.grants[0].authorization_id
    if mode == 'delayed_terminal':
        end = time.monotonic()+10.
        while time.monotonic() < end:
            assert port.poll_terminal() is None and lock.locked()
            assert f.run().reason == 'MOTION_SUBMISSION_UNRESOLVED'
            time.sleep(.05)
    assert f.run().reason == 'MOTION_SUBMISSION_UNRESOLVED'
    assert len(c.state.goals) == before+1
    c.state.execution_gate.set()
    outcome = until(port.poll_terminal)
    assert outcome.terminal and not outcome.success and not lock.locked()
    assert not f.run().submitted and len(state.grants) == 1


@pytest.mark.parametrize('mode, status', [('abort', 6), ('wrong_end', 4), ('moveit_failure', 4)])
def test_failed_grpstop_never_discharges_motion(hardware, mode, status):
    state, f, port, lock = hardware
    f.c.state.mode = mode
    state.verified = False
    state.success = mode == 'wrong_end'
    result = f.run()
    assert not result.success and not result.terminal
    until(lambda: port.hardware._receipt is not None)
    assert port._active.result.status == status
    assert not port.hardware._receipt.stop_confirmed
    assert port.poll_terminal() is None and lock.locked()
    assert f.run().reason == 'MOTION_SUBMISSION_UNRESOLVED'


def test_positive_native_response_after_loss_is_discarded(hardware):
    state, f, port, lock = hardware
    def validate(*args, **kwargs):
        positive = f.validate(*args, **kwargs)
        assert positive.receipt.accepted
        state.high = False
        until(port.watchdog.check)
        return positive
    result = f.run(validate_current=validate)
    assert not result.submitted and not state.grants and not lock.locked()
    assert port.watchdog.phase == 'CARRY_FAULT'


def test_loss_while_checking_successful_endpoint_wins(hardware):
    state, f, port, lock = hardware
    def sample():
        if f.c.state.results:
            state.high = False
            until(lambda: port.watchdog.fault)
        return f.c.sample()
    result = f.run(read_joints=sample)
    assert not result.success and lock.locked()
    assert port._active.result.status == 4
    assert not until(port.poll_terminal).success
    assert state.stops and port.watchdog.phase == 'CARRY_FAULT'


def test_different_native_knot_digest_refuses_authorization(hardware):
    state, f, port, lock = hardware
    def validate(*args, **kwargs):
        return replace(f.validate(*args, **kwargs), trajectory_digest='0'*64)
    result = f.run(validate_current=validate)
    assert not result.submitted and not state.grants and not lock.locked()
    assert result.reason == 'NATIVE_TRAJECTORY_DIGEST_MISMATCH'


def test_loss_with_grant_reply_pending_revokes_without_action(hardware, monkeypatch):
    state, f, port, lock = hardware
    before = len(f.c.state.goals)
    authorize = port.hardware.authorize
    def delayed(ticket, deadline):
        authorize(ticket, deadline)
        state.high = False
        until(lambda: state.stops)
    monkeypatch.setattr(port.hardware, 'authorize', delayed)
    outcome = f.run()
    assert not outcome.submitted and not outcome.success
    assert len(f.c.state.goals) == before and len(state.stops) == 1
    assert not until(port.poll_terminal).success
    assert not lock.locked() and port.watchdog.phase == 'CARRY_FAULT'
