from concurrent.futures import Future
from hashlib import sha256
import json
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from action_msgs.srv import CancelGoal
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message

from luggage_msgs.msg import RouteLegResultV2
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation import motion
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS


@pytest.fixture
def view(monkeypatch):
    zero = (0.,)*6
    leg = OperationLeg('post_place_explore', 'retreat', 'view', 'scene', 1, OPERATION_JOINTS,
                       (JointKnot(zero, zero, zero, (), 0), JointKnot((.1,)*6, zero, zero, (), 10**9)))
    wire = _wire_leg(leg)
    wire.load_state_index = 0
    scene = PlanningScene()
    snapshot = NS(model_hash='model', scene_revision='scene', scene_cdr=serialize_message(scene))
    key = dict(request_id='view', scene_digest=sha256(snapshot.scene_cdr).hexdigest(),
               route_digest=sha256(json.dumps(leg.trajectory_record(), sort_keys=True).encode()).hexdigest())
    request = ValidateRouteV2.Request(**key, legs=[wire], load_state_scenes=[scene], scene_revision='scene',
                                      joint_velocity_limits=[1.]*6, joint_acceleration_limits=[1.]*6)
    checked = RouteLegResultV2(edge_id=leg.name, valid=True, n_samples=wire.n_samples,
                               first_invalid_sample=wire.n_samples, min_distance_m=[.1]*wire.n_samples)
    response = ValidateRouteV2.Response(**key, all_valid=True, model_sha256='model', leg_results=[checked])
    port = object.__new__(motion.StrictOperationMotionPort)
    case = NS(port=port, now=10**9, cancelled=False, records=[], sent=[], delay=1,
              ack=Future(), result=Future(), proof=NS(expires=2.), leg=leg, snapshot=snapshot,
              request=request, response=response)
    monkeypatch.setattr(motion, 'time', NS(monotonic=lambda: case.now / 10**9, monotonic_ns=lambda: case.now))
    port.motion_lock, port._lock = threading.Lock(), threading.RLock()
    port._active = port.hardware = port.watchdog = None
    port._controller_active, port._controller_status_stamp_ns = False, 10**10
    port._stop_message, port._stop_publisher = NS, Mock()
    port.node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=case.now)))
    port.action = ExecuteTrajectory
    port.max_joint_age_ns = 10**9
    port.start_tolerance_rad = port.end_tolerance_rad = .01
    port.exploration_guard = NS(verify=lambda token, path, pinned: token is case.proof and pinned is snapshot
                                and path == wire.knots and case.now / 10**9 < token.expires)

    def record(kind, raw):
        case.records.append((kind, raw))
        if kind == 'motion_dispatch.json':
            case.now += 100
            case.on_write()

    def send(goal):
        case.sent.append(case.now)
        case.now += case.delay
        return case.ack

    def joints():
        q = leg.knots[-1 if case.sent else 0].positions
        return motion.MeasuredJointSample(q, case.now, True, zero)

    case.on_write = lambda: None
    port.recorder = record
    port.client = NS(server_is_ready=lambda: True, send_goal_async=send)
    cancel = Future()
    cancel.set_result(CancelGoal.Response())
    case.handle = NS(accepted=True, goal_id=NS(uuid=bytes(range(16))),
                     cancel_goal_async=Mock(return_value=cancel), get_result_async=Mock(return_value=case.result))
    case.terminal = ExecuteTrajectory.Impl.GetResultService.Response(status=4)
    case.terminal.result.error_code.val = 1
    case.run = lambda: port.execute_observation(
        leg, model_sha256='model', validate_current=lambda _: (request, response), source_current=lambda: True,
        read_joints=joints, deadline=5., cancelled=lambda: case.cancelled, clearance=case.proof, snapshot=snapshot)
    return case


@pytest.mark.parametrize('guarded', [True, False])
def test_acceptance_records_send_interval_before_callbacks(view, guarded):
    if not guarded:
        view.port.exploration_guard = None
    view.ack.set_result(view.handle)
    view.result.set_result(view.terminal)
    register = view.ack.add_done_callback

    def delayed(callback):
        view.now = 3*10**9
        register(callback)

    view.ack.add_done_callback = delayed
    assert view.run().success
    assert not view.port.motion_lock.locked()
    assert [name for name, _ in view.records] == [
        'observation_motion_goal', 'observation_motion_admission.json', 'motion_measured_joints',
        'motion_dispatch.json', 'motion_acceptance', 'motion_terminal', 'motion_measured_joints']
    assert view.sent == [10**9 + 100]
    expected = dict(accepted=True, goal_uuid=list(range(16)))
    if guarded:
        expected.update(send_begin_monotonic_ns=view.sent[0], send_return_monotonic_ns=view.sent[0]+1)
        admission = json.loads(dict(view.records)['observation_motion_admission.json'])
        assert admission['robot_state_stamp_ns'] == view.leg.robot_state_stamp_ns
        assert admission['native_validation_id'] == motion.view_response_digest(view.response)
    assert json.loads(dict(view.records)['motion_acceptance']) == expected


@pytest.mark.parametrize('field', ['request_id', 'route_digest', 'scene_digest'])
def test_guarded_view_rejects_matching_native_echoes_for_another_input(view, field):
    for message in (view.request, view.response):
        setattr(message, field, 'e'*64)
    outcome = view.run()
    assert outcome.reason == 'EXPLORATION_CLEARANCE_REQUIRED'
    assert outcome.terminal and not outcome.submitted and not view.sent
    assert not view.port.motion_lock.locked()


def test_guarded_certification_hashes_the_captured_scene_before_native_validation(view, monkeypatch):
    from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
    import rclpy.serialization

    explorer = object.__new__(PostPlaceExplorer)
    explorer.motion = view.port
    native = NS(service=ValidateRouteV2, client=object(), velocity_limits=[1.]*6,
                acceleration_limits=[1.]*6, max_samples=50000)
    rpc = Mock()
    rpc.call.return_value = view.response
    explorer.ports = NS(native=native, snapshot=view.snapshot, deadline=5., released=True, rpc=rpc, revision='scene')
    monkeypatch.setattr(rclpy.serialization, 'serialize_message', Mock(side_effect=AssertionError))
    request, response = explorer.certify(view.leg)
    assert rpc.call.call_args.args[1] is request
    assert request.scene_digest == response.scene_digest == sha256(view.snapshot.scene_cdr).hexdigest()
    assert request.route_digest == response.route_digest


@pytest.mark.parametrize('fault', ['expiry', 'deadline', 'cancelled', 'cancel', 'io'])
def test_unsent_view_drops_ownership_after_slow_intent_write(view, fault):
    def on_write():
        if fault == 'expiry':
            view.now = 2*10**9
        elif fault == 'deadline':
            view.now = 5*10**9
        elif fault == 'cancelled':
            view.cancelled = True
        elif fault == 'cancel':
            worker = threading.Thread(target=view.port.cancel)
            worker.start()
            worker.join(1.)
            assert not worker.is_alive()
        else:
            raise OSError('intent unavailable')

    if fault == 'deadline':
        view.proof.expires = 6.
    view.on_write = on_write
    outcome = view.run()
    assert outcome.terminal and not outcome.submitted and not outcome.success
    assert outcome.reason == dict(expiry='INVALID_OR_EXPIRED_ULD_CLEARANCE', deadline='DEADLINE',
                                  cancelled='CANCELLED', cancel='CANCELLED', io='intent unavailable')[fault]
    assert not view.sent and view.records[-1][0] == 'motion_dispatch.json'
    assert view.port._active is None and not view.port.motion_lock.locked()
    view.port._stop_publisher.publish.assert_not_called()


@pytest.mark.parametrize('delayed', [False, True])
def test_expiry_inside_send_retains_goal_until_terminal_and_standstill(view, delayed):
    view.delay = 10**9 - 100
    if not delayed:
        view.ack.set_result(view.handle)
    outcome = view.run()
    assert outcome.submitted and not outcome.terminal and not outcome.success
    assert outcome.reason == 'INVALID_OR_EXPIRED_ULD_CLEARANCE'
    assert view.port.motion_lock.locked() and view.run().reason == 'MOTION_SUBMISSION_UNRESOLVED'
    if delayed:
        view.port._stop_publisher.publish.assert_not_called()
        view.now += 10**8
        view.ack.set_result(view.handle)
    view.handle.get_result_async.assert_called_once_with()
    view.handle.cancel_goal_async.assert_called_once_with()
    view.port._stop_publisher.publish.assert_called_once()
    assert view.port.poll_terminal() is None and view.port.motion_lock.locked()
    view.result.set_result(view.terminal)
    assert view.port.poll_terminal() is None and view.port.motion_lock.locked()
    view.now += 10**8
    stopped = view.port.poll_terminal()
    assert stopped.terminal and not stopped.success and stopped.reason == outcome.reason
    assert view.port._active is None and not view.port.motion_lock.locked()
