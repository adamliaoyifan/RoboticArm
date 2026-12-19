"""Synthetic CPS transport and Humble receipt checks, with no robot connection."""

import math
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.action import GoalResponse
from rclpy.serialization import deserialize_message, serialize_message

from luggage_msgs.msg import ExecutorStopStateV1
from elfin_trajectory_executor import huayan_interface as hw
from elfin_trajectory_executor.cps_parse import parse_robot_state
from elfin_trajectory_executor.goal_ownership import SingleGoalOwner
from elfin_trajectory_executor.trajectory_executor_node import TrajectoryExecutorNode
from .test_fake_cps_execute import _iface, _q, _traj


@pytest.mark.parametrize("row", [
    None, [], "0100000001111", [0]*12, [0]*14, [0]*12 + ["x"],
    ["0", "1", "false"] + [0]*10, [0]*3 + ["1.5"] + [0]*9,
    [0]*4 + [6] + [0]*8, [0]*7 + [2] + [0]*5, [0]*8 + [math.nan] + [0]*4,
])
def test_strict_parser(row):
    assert parse_robot_state(row) is None


def test_controller_wire_order():
    state = parse_robot_state("1 0 1 40083 3 0 1 0 1 1 0 1 0".split())
    assert state.moving and not state.enabled and state.error
    assert (state.error_code, state.error_axis) == (40083, 3)
    assert not state.brake_released and state.pause and not state.estop
    assert state.safety_guard and state.electrified and not state.connected
    assert state.blending_done and not state.in_actual_pose and state.fault


def test_standstill_requires_a_continuous_window_of_fresh_positions():
    iface, cps, _ = _iface()
    window = hw._StandstillWindow()
    for stamp, radians in [(0, 0.), (50, .001), (100, .001), (151, .001), (201, .001)]:
        assert not window.observe(stamp * 10**6, [math.degrees(radians)] * 6)
    assert window.observe(251_000_000, [math.degrees(.001)] * 6)
    before = time.time_ns()
    receipt = iface._safe_stop()
    assert before <= receipt.stamp_ns <= time.time_ns()
    assert time.time_ns() - before >= 100_000_000
    assert receipt.stop_confirmed and receipt.standstill_confirmed
    assert not receipt.fault_latched and not iface.is_ready
    assert cps.calls.count("HRIF_ReadRobotState") >= 4
    assert "HRIF_GrpReset" not in cps.calls


@pytest.mark.parametrize("fault", [
    "nonzero", "exception", "moving", "malformed", "duplicate", "reversed",
    "estop", "safety_guard", "error", "error_code", "disconnected", "nan", "fast",
])
def test_unverified_stop_blocks_all_reconnect_and_admission(monkeypatch, fault):
    iface, cps, _ = _iface()
    monkeypatch.setattr(hw, "STOP_TIMEOUT_S", .18)
    if fault == "nonzero":
        cps.HRIF_GrpStop = lambda *args: 40083
    elif fault == "exception":
        cps.HRIF_GrpStop = Mock(side_effect=OSError("dropped"))
    elif fault == "malformed":
        cps.state.pop()
    elif fault in ("duplicate", "reversed", "fast"):
        values = iter(range(50))
        first = time.monotonic_ns()

        def read():
            n = next(values)
            return {"duplicate": first, "reversed": first-n, "fast": time.monotonic_ns()}[fault], _q(n)
        iface._read_joint_sample = read
    elif fault == "nan":
        cps.positions[3] = math.nan
    elif fault == "disconnected":
        cps.state[10] = 0
    else:
        cps.state[dict(moving=0, estop=7, safety_guard=8, error=2, error_code=3)[fault]] = 1

    receipt = iface._safe_stop()
    if fault == "nonzero":
        assert receipt.stop_return_code == 40083
    if fault == "malformed":
        assert receipt.robot_state is None
    assert not receipt.standstill_confirmed and not receipt.stop_confirmed
    assert receipt.fault_latched and iface.motion_blocked and not iface.is_ready
    assert "HRIF_GrpReset" not in cps.calls and "HRIF_GrpEnable" not in cps.calls
    iface.disconnect()
    cps.calls.clear()
    assert not iface.connect() and not iface._ensure_connected() and not iface._do_connect()
    goal = _traj([_q(-2.)], [0])
    node = SimpleNamespace(_iface=iface, _publish_event=Mock(), _goal_owner=SingleGoalOwner())
    request = SimpleNamespace(trajectory=goal)
    assert TrajectoryExecutorNode._goal_callback(node, request) == GoalResponse.REJECT
    assert not node._goal_owner.busy
    assert iface.execute(goal, None, threading.Event()) == hw.RESULT_ERROR
    assert iface.execute_servo_j_path([_q(0.)], None, threading.Event()) == hw.RESULT_ERROR
    assert not cps.calls


def test_blocked_socket_cannot_rearm_on_late_success(monkeypatch):
    iface, cps, _ = _iface()
    monkeypatch.setattr(hw, "STOP_TIMEOUT_S", .05)
    release = threading.Event()
    started = threading.Event()
    finished = threading.Event()

    def delayed(*args):
        started.set()
        release.wait(1.)
        finished.set()
        return 0

    cps.HRIF_GrpStop = delayed
    thread = threading.Thread(target=iface._safe_stop)
    thread.start()
    assert started.wait(.5)
    assert iface.motion_blocked and not iface.connect()
    thread.join(.5)
    assert not thread.is_alive()
    release.set()
    assert finished.wait(.5)
    assert iface.last_stop.fault_latched and not iface.last_stop.stop_confirmed
    assert not iface._ensure_connected()


def test_idle_blending_done_does_not_release_next_command():
    iface, cps, _ = _iface()
    cps.HRIF_IsBlendingDone = lambda box, robot, result: result.append(True) or 0
    cps.HRIF_WayPoint = lambda *args: cps.waypoint_args.append(args) or 0
    result = iface.execute(_traj([_q(-5.), _q(-10.)], [0, 1]), lambda _: None,
                           threading.Event(), goal_id="no-progress")
    assert result == hw.RESULT_ERROR
    assert len(cps.waypoint_args) == 1
    assert iface.last_stop.fault_latched and "progress" in iface.last_stop.reason


@pytest.mark.parametrize("backend", ["servo_j", "waypoint"])
@pytest.mark.parametrize("outcome", ["cancel", "unconfirmed", "exception", "refuse"])
def test_backends_publish_one_correlated_receipt_and_map_action_result(backend, outcome):
    node = Mock()
    node._execution_backend = backend
    node._servo_j_servo_time = .02
    node._servo_j_lookahead_time = .1
    node._goal_owner = SingleGoalOwner()
    node._servo_j_path_from_trajectory.return_value = [_q(0.)]
    iface, cps, _ = _iface(
        execution_backend=backend,
        stop_callback=lambda receipt: TrajectoryExecutorNode._publish_stop_state(node, receipt))
    node._iface = iface
    goal = Mock()
    goal.is_active = False
    goal.goal_id.uuid = bytes(range(16))
    goal.request.trajectory = _traj([_q(-1.)], [0])
    goal_id = goal.goal_id.uuid.hex()
    assert node._goal_owner.try_reserve() and node._goal_owner.bind(goal_id)
    sent = []

    def send(*args):
        sent.append(args)
        if outcome == "exception":
            raise OSError("simulated transport error")
        if outcome == "refuse":
            return 20018
        if outcome == "unconfirmed":
            cps.state[7] = 1
        node._goal_owner.cancel(goal_id)
        return 0

    cps.HRIF_WayPoint = cps.HRIF_PushServoJ = send
    cps.HRIF_StartServo = lambda *args: 0
    result = TrajectoryExecutorNode._execute_callback(node, goal)
    assert len(sent) == 1 and cps.calls.count("HRIF_GrpStop") == 1
    assert not node._goal_owner.busy and "HRIF_GrpReset" not in cps.calls
    node._stop_pub.publish.assert_called_once()
    msg = node._stop_pub.publish.call_args.args[0]
    # Exercise the compiled Humble C type support and the IDL wire format.
    msg = deserialize_message(serialize_message(msg), ExecutorStopStateV1)
    assert (msg.source_instance, msg.goal_id, msg.request_sequence) == (iface.vacuum_sample.source_instance, goal_id, 1)
    assert msg.stamp.sec * 10**9 + msg.stamp.nanosec == iface.last_stop.stamp_ns
    assert msg.stop_return_code == 0 and msg.robot_state_valid and msg.reason
    assert msg.estop == (outcome == "unconfirmed")
    assert msg.fault_latched == (outcome != "cancel")
    assert msg.stop_confirmed == msg.standstill_confirmed == (outcome != "unconfirmed")
    if outcome == "cancel":
        goal.canceled.assert_called_once()
        assert result.error_code == 0
    else:
        goal.abort.assert_called_once()
        assert result.error_code != 0 and iface.motion_blocked
    goal.succeed.assert_not_called()


@pytest.mark.parametrize("signal", [2, 7, 8])
def test_transient_controller_fault_blocks_followup_even_after_bit_clears(signal):
    seen = []
    iface, cps, _ = _iface(stop_callback=seen.append)
    cps.state[signal] = 1
    iface.read_robot_fault()
    cps.state[signal] = 0
    assert len(seen) == 1 and seen[0].fault_latched
    assert not iface.connect() and not iface.check_motion_ready()
    assert "HRIF_GrpEnable" not in cps.calls and "HRIF_GrpReset" not in cps.calls


def test_active_estop_before_enable_and_before_action_admission():
    for entry in ("connect", "action"):
        iface, cps, _ = _iface()
        cps.state[7] = 1
        if entry == "connect":
            cps.state[1] = 0
            assert not iface.connect()
        else:
            node = Mock(_iface=iface, _goal_owner=SingleGoalOwner())
            request = SimpleNamespace(trajectory=_traj([_q(0.)], [0.]))
            assert TrajectoryExecutorNode._goal_callback(node, request) == GoalResponse.REJECT
            assert not node._goal_owner.busy
        assert iface.last_stop.robot_state.estop and iface.motion_blocked
        assert "HRIF_GrpEnable" not in cps.calls and "HRIF_GrpReset" not in cps.calls


def test_fault_between_servo_pushes_prevents_new_motion():
    iface, cps, _ = _iface()
    cps.HRIF_StartServo = lambda *args: 0
    cps.HRIF_PushServoJ = Mock(return_value=0)

    def feedback(_positions):
        cps.state[8] = 1
        iface.read_robot_fault()
        cps.state[8] = 0

    result = iface.execute_servo_j_path([_q(0.)], feedback, threading.Event(),
                                        goal_id="servo-guard")
    assert result == hw.RESULT_ERROR
    assert iface.last_stop.goal_id == "servo-guard" and iface.last_stop.fault_latched
    cps.HRIF_PushServoJ.assert_called_once()
    assert cps.calls.count("HRIF_GrpStop") == 1


def test_unpublished_receipt_blocks_cancellation_success():
    iface, _, _ = _iface(stop_callback=Mock(side_effect=RuntimeError("DDS offline")))
    cancel = threading.Event()
    cancel.set()
    assert iface.execute(_traj([_q(-3.)], [0.]), None, cancel) == hw.RESULT_ERROR
    assert iface.motion_blocked and not iface.connect()


@pytest.mark.parametrize("method", ["HRIF_StartServo", "HRIF_InitServoEsJ"])
def test_servo_startup_error_stops_and_latches(method):
    iface, cps, _ = _iface()
    cps.HRIF_StartServo = lambda *args: 0
    setattr(cps, method, lambda *args: 20018)
    result = iface.execute_servo_j_path([_q(0.)], None, threading.Event(), goal_id="open")
    assert result == hw.RESULT_ERROR
    assert iface.last_stop.goal_id == "open" and iface.last_stop.fault_latched
    assert method in iface.last_stop.reason
    assert not iface._ensure_connected() and "HRIF_GrpReset" not in cps.calls


@pytest.mark.parametrize("stop_code", [0, 20018])
def test_humble_cancel_result_and_stop_receipt_over_dds(monkeypatch, stop_code):
    """Run the production ROS server against an in-memory CPS double only."""
    import rclpy
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from .test_action_single_goal import _goal, _wait
    from .test_fake_cps_execute import FakeCPS

    cps = FakeCPS()
    polling, received = threading.Event(), threading.Event()
    receipts = []

    def busy(box, robot, result):
        polling.set()
        result.append(False)
        return 0

    def receive(msg):
        receipts.append(msg)
        received.set()

    cps.HRIF_IsMotionDone = busy
    cps.HRIF_GrpStop = Mock(return_value=stop_code)
    monkeypatch.setattr(hw.HuayanInterface, "_import_cps", staticmethod(lambda: cps))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    name = "/test/verified_stop/follow_joint_trajectory"
    rclpy.init(args=["--ros-args", "-p", "mode:=real", "-p", f"action_name:={name}"])
    server = TrajectoryExecutorNode()
    listener = rclpy.create_node("test_stop_listener")
    listener.create_subscription(ExecutorStopStateV1, "/trajectory_executor/stop_state_v1",
                                 receive, 10)
    client = ActionClient(listener, FollowJointTrajectory, name)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(listener)
    executor.add_node(server)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        assert client.wait_for_server(timeout_sec=5.)
        from luggage_msgs.srv import AuthorizeHardwareLegV1
        from elfin_trajectory_executor.hardware_authorization import trajectory_digest
        auth = listener.create_client(AuthorizeHardwareLegV1, "/trajectory_executor/authorize_hardware_leg_v1")
        assert auth.wait_for_service(timeout_sec=5.)
        request = AuthorizeHardwareLegV1.Request
        profile = _wait(auth.call_async(request(command=request.PROFILE)))
        assert profile.accepted
        action = _goal(.1, 1.)
        assert not _wait(client.send_goal_async(action)).accepted
        grant = request(command=request.AUTHORIZE, authorization_id="stop-test", request_id="req",
                        plan_digest="a"*64, leg_name="align", expected_backend="waypoint",
                        trajectory_digest=trajectory_digest(action.trajectory),
                        profile_digest=profile.profile_digest, controller_session=profile.controller_session,
                        expires_monotonic_ns=time.monotonic_ns()+2_000_000_000)
        assert _wait(auth.call_async(grant)).accepted
        goal = _wait(client.send_goal_async(action))
        assert goal.accepted and polling.wait(5.)
        assert _wait(goal.cancel_goal_async()).goals_canceling
        terminal = _wait(goal.get_result_async())
        assert received.wait(5.) and len(receipts) == 1
        receipt = receipts[0]
        assert receipt.goal_id == bytes(goal.goal_id.uuid).hex()
        assert receipt.stop_return_code == stop_code
        assert receipt.stop_confirmed == (stop_code == 0)
        assert receipt.fault_latched == (stop_code != 0)
        cps.HRIF_GrpStop.assert_called_once()
        if stop_code:
            assert terminal.status == GoalStatus.STATUS_ABORTED
            assert terminal.result.error_code != 0
            assert not _wait(client.send_goal_async(_goal(.2, 1.))).accepted
        else:
            assert terminal.status == GoalStatus.STATUS_CANCELED
        assert len(cps.waypoint_args) == 1
    finally:
        executor.shutdown()
        thread.join(timeout=5.)
        listener.destroy_node()
        server.destroy_node()
        rclpy.shutdown()
