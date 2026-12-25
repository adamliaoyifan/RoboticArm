"""Action feedback at the release barrier must retain both observer windows."""
import json
import threading
from types import SimpleNamespace as NS

import pytest

from luggage_planning.joint_operation.execution import JointOperationExecution
from luggage_sim_runtime.driver_command import newton_driver_command
from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS
from test_operation_sim_driver import capture_host, driver_module


def release_command(success):
    execution = JointOperationExecution(start_tolerance_rad=.01)
    execution.plan = NS(plan_digest='test')
    execution.may_have_payload = True
    pending = execution._command('confirm_release', 'WAIT_RELEASE')
    command = execution.release_confirmed(pending.token, success=success)
    assert execution.may_have_payload == (not success)
    return command


def execute(module, host, *stages):
    def send(goal, *, feedback_callback):
        for stage in stages:
            feedback_callback(NS(feedback=NS(next_leg_index=5, stage=stage)))
        return NS(accepted=True, get_result_async=lambda: 'terminal')

    client = NS(wait_for_server=lambda **kw: True, send_goal_async=send)
    assert module.OperationSimDriver.action(host, client, object(), 'execute', 10.) == 'terminal'


def test_release_without_exploration_reserves_terminal_ring(tmp_path):
    module = driver_module()
    source = ObserverFailureCapture(tmp_path/'observer_failure')
    host = capture_host(module, NS(
        args=NS(box_count=None), _capture_lock=threading.RLock(), _operation_capture=None,
        failure_capture=source, future=lambda value, *args: value))
    host.trigger_operation_capture = module.OperationSimDriver.trigger_operation_capture.__get__(host)
    try:
        for topic in FAILURE_SENSOR_TOPICS:
            source.add(topic, 'fixture', b'before', stamp_ns=20*10**9)
        execute(module, host, 'confirm_release', release_command(True).kind, 'execute_leg')
        assert host._operation_capture is source
        terminal = host.failure_capture
        assert terminal is not source
        assert terminal.trigger_time is None
        for topic in FAILURE_SENSOR_TOPICS:
            for capture in source, terminal:
                capture.add(topic, 'fixture', b'after', stamp_ns=31*10**9)
        terminal.trigger()
    finally:
        assert host.close_captures() == []
    operation = json.loads((source.folder/'summary.json').read_text())
    assert operation['complete'] and operation['post_deadline_source_s'] == 30.
    assert operation['post_bracket_topics'] == sorted(FAILURE_SENSOR_TOPICS)
    returned = json.loads((terminal.folder/'summary.json').read_text())
    assert returned['complete'] and returned['trigger_monotonic_s'] > operation['trigger_monotonic_s']


@pytest.mark.parametrize('count,explicit,expected', [
    (None, False, [1]), (1, False, []), (1, True, [0, 1, 2]),
    (2, False, [2]), (3, False, [2])])
def test_capture_feedback_mode(count, explicit, expected):
    module = driver_module()
    hits = []
    host = capture_host(module, NS(
        args=NS(box_count=count, capture_operation=explicit),
        future=lambda value, *args: value, trigger_operation_capture=lambda: hits.append(index)))
    for index, stage in enumerate(('confirm_release', release_command(True).kind, 'post_place_explore:0')):
        execute(module, host, stage)
    assert hits == expected


def test_failed_release_does_not_freeze_the_rolling_window():
    module = driver_module()
    assert release_command(False) is None
    host = capture_host(module, NS(
        args=NS(box_count=None), future=lambda value, *args: value,
        trigger_operation_capture=lambda: pytest.fail('release not confirmed')))
    execute(module, host, 'RELEASE_EFFECT_PENDING', 'confirm_release')


def test_uncapped_capture_rejects_explicit_whole_operation_stream():
    command = newton_driver_command('/operation', start=True, box_count=None)
    with pytest.raises(SystemExit):
        driver_module().parse_args([*command[2:], '--capture-operation'])


def test_quick_return_waits_for_last_sensor_to_cross_release_window(tmp_path):
    module = driver_module()
    capture = ObserverFailureCapture(tmp_path/'operation')
    host = NS(_operation_capture=capture, args=NS(failure_hold_s=0.))
    try:
        for topic in FAILURE_SENSOR_TOPICS:
            capture.add(topic, 'fixture', b'before', stamp_ns=10**9)
        capture.trigger(post_window_s=10.)
        for topic in FAILURE_SENSOR_TOPICS:
            capture.add(topic, 'fixture', b'at', stamp_ns=11*10**9)
        for topic in FAILURE_SENSOR_TOPICS[:-1]:
            capture.add(topic, 'fixture', b'after', stamp_ns=11*10**9+1)
        with pytest.raises(TimeoutError, match='RELEASE_CAPTURE'):
            module.OperationSimDriver.require_release_capture(host)
        host.args.failure_hold_s = 2.
        with capture.lock:
            thread = threading.Thread(target=capture.add, args=(FAILURE_SENSOR_TOPICS[-1], 'fixture', b'after'),
                                      kwargs={'stamp_ns': 11*10**9+1})
            thread.start()
            module.OperationSimDriver.require_release_capture(host)
        thread.join()
        assert capture.post_brackets == set(FAILURE_SENSOR_TOPICS)
    finally:
        capture.close()


def test_missing_release_feedback_blocks_new_arrival():
    module = driver_module()
    with pytest.raises(RuntimeError, match='RELEASE_CAPTURE_MISSING'):
        module.OperationSimDriver.require_release_capture(NS(_operation_capture=None))


@pytest.mark.parametrize('damage', ['closed', 'dropped'])
def test_disrupted_release_capture_refuses_completion(tmp_path, damage):
    capture = ObserverFailureCapture(tmp_path/'operation', record_bytes_limit=2)
    try:
        capture.add('/tf', 'fixture', b'ok', stamp_ns=0)
        capture.trigger(post_window_s=10.)
        if damage == 'closed':
            capture.close()
        else:
            assert not capture.add('/tf', 'fixture', b'oversize', stamp_ns=11*10**9)
        with pytest.raises(RuntimeError, match='RELEASE_CAPTURE_INCOMPLETE'):
            capture.wait_for_post_brackets(('/tf',), 0.)
    finally:
        capture.close()


@pytest.mark.parametrize('delay', [25., 25.000001])
def test_release_wait_times_lock_reacquisition(tmp_path, delay):
    now = 100.
    capture = ObserverFailureCapture(tmp_path/'operation', clock=lambda: now)
    capture.add('/tf', 'fixture', b'pre', stamp_ns=0)
    capture.trigger(post_window_s=10.)

    def callback():
        nonlocal now
        with capture.lock:
            capture.add('/tf', 'fixture', b'after', stamp_ns=11*10**9)
            now += delay

    thread = threading.Thread(target=callback)
    try:
        with capture.lock:
            thread.start()
            if delay > 25.:
                with pytest.raises(TimeoutError, match='RELEASE_CAPTURE_TIMEOUT'):
                    capture.wait_for_post_brackets(('/tf',), 25.)
            else:
                receipt = capture.wait_for_post_brackets(('/tf',), 25.)
                assert receipt['complete'] and receipt['elapsed_wall_s'] == delay
    finally:
        thread.join(timeout=1.)
        capture.close()
    assert not thread.is_alive()
    wait = json.loads((capture.folder/'summary.json').read_text())['post_wait']
    assert wait['complete'] is (delay <= 25.)
    assert wait['started_monotonic_s'] == 100.
    assert wait['finished_monotonic_s'] == 100. + delay
    assert wait['wall_budget_s'] == 25.


def test_release_wait_includes_time_before_capture_lock(tmp_path):
    capture = ObserverFailureCapture(tmp_path/'operation', clock=lambda: 126.)
    try:
        capture.add('/tf', 'fixture', b'pre', stamp_ns=0)
        capture.trigger(post_window_s=10.)
        capture.add('/tf', 'fixture', b'after', stamp_ns=11*10**9)
        with pytest.raises(TimeoutError, match='RELEASE_CAPTURE_TIMEOUT'):
            capture.wait_for_post_brackets(('/tf',), 25., started=100.)
    finally:
        capture.close()
