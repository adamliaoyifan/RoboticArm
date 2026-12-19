"""Hardware-only admission, stop provenance and terminal payload ownership."""
import time
from types import SimpleNamespace

import pytest

from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.msg import ExecutorStopStateV1
from luggage_planning.joint_operation.certification import _valid_response, execution_limits, _wire_leg
from luggage_planning.joint_operation.hardware_dispatch import HardwareDispatch
from luggage_planning.joint_operation.payload_watchdog import PayloadWatchdog
from luggage_planning.joint_operation.stop_confirmation import verified_executor_stop
from test_joint_operation_certification import fixture
from test_joint_operation_execution import at_carry
from test_joint_operation_runtime import runtime_boundary
from test_payload_watchdog import sample


@pytest.mark.parametrize('row', [(), (0.,)*6, (-.1,)*6, (.1,)*5, (.1,)*7,
                                  (.1,)*5+(float('nan'),), (float('inf'),)*6])
@pytest.mark.parametrize('key', ['joint_velocity_limits', 'joint_acceleration_limits'])
def test_invalid_timed_request_cannot_be_redeemed_by_positive_reply(key, row):
    req, reply = fixture()
    setattr(req, key, row)
    assert _valid_response(reply, req, 'model') == 'INVALID_EXECUTION_LIMITS'


def test_geometric_receipt_cannot_be_rebound_to_execution():
    req, reply = fixture()
    req.route_digest = reply.route_digest = 'GEOMETRIC_ONLY/route'
    assert _valid_response(reply, req, 'model') == 'GEOMETRIC_RECEIPT_NOT_EXECUTABLE'


def test_hardware_profile_narrows_admission_without_retiming():
    plan, _, _, _ = at_carry()
    leg = plan.legs[0]
    port = HardwareDispatch.__new__(HardwareDispatch)
    port.profile = SimpleNamespace(velocity_deg_s=17., acceleration_deg_s2=18.)
    start = _wire_leg(leg).knots
    with pytest.raises(ValueError, match='EXCEED_CONTROLLER'):
        port.prepare(start, 'request', 'a'*64, 0, 'align', ((.314,)*6, (.314,)*6), time.monotonic()+1.)
    assert _wire_leg(leg).knots == start
    assert execution_limits([1.]*6, [2.]*6) == ((1.,)*6, (2.,)*6)
    with pytest.raises(ValueError):
        execution_limits([1.]*6, [2.]*6, hardware=True)


@pytest.mark.parametrize('change', [dict(source_instance='other'), dict(goal_id='other'),
    dict(stop_return_code=1), dict(robot_state_valid=False), dict(moving=True), dict(estop=True),
    dict(safety_guard=True), dict(stop_confirmed=False), dict(standstill_confirmed=False),
    dict(request_sequence=0), dict(fault_latched=True)])
def test_stop_requires_exact_session_goal_time_and_positive_standstill(change):
    msg = ExecutorStopStateV1(source_instance='session', goal_id='fjt', request_sequence=1,
        robot_state_valid=True, standstill_confirmed=True, stop_confirmed=True)
    msg.stamp.nanosec = 10
    assert verified_executor_stop(msg, 'session', 'fjt', 5, 15)
    assert not verified_executor_stop(msg, 'session', 'fjt', 11, 15)
    assert not verified_executor_stop(msg, 'session', 'fjt', 5, 9)
    for field, value in change.items():
        setattr(msg, field, value)
    assert not verified_executor_stop(msg, 'session', 'fjt', 5, 15)


def test_runtime_loss_overrides_terminal_success_and_retains_owner():
    runtime = runtime_boundary()
    plan, runtime.machine, _, _ = at_carry()
    runtime.watchdog = PayloadWatchdog(lambda: None, clock_ns=lambda: 20)
    runtime.watchdog.update(sample())
    runtime.watchdog.arm('req', 'carry', 'source')
    runtime.watchdog.update(sample(2, 15, di0=0))
    runtime._active.acquire()
    runtime.owner.motion_lock.acquire()
    runtime._uncertain = False
    saved, aborted = [], []
    runtime.journal.write = saved.append
    handle = SimpleNamespace(request=SimpleNamespace(plan=plan), is_cancel_requested=False,
                             abort=lambda: aborted.append(True))
    result = ExecuteJointOperationV2.Result(success=True, outcome='COMPLETE', motion_terminal=True)
    owner = runtime.session
    runtime.finish_action(handle, result, plan)
    assert aborted and runtime.session is owner and runtime.owner.motion_lock.locked()
    assert not result.motion_terminal and not result.success and result.may_have_payload
    assert result.outcome == 'CARRY_FAULT' and saved[-1]['may_have_payload']
    assert 'VACUUM_SEAL_LOST' in result.reason
