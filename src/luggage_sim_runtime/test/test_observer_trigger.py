"""A single frozen ROS clock is charged to the existing terminal ring."""
import gzip
import json
import threading
from types import SimpleNamespace

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from luggage_msgs.srv import PrepareJointOperationV2 as Prepare

from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_sim_runtime.sensor_window_progress import (
    FAILURE_SENSOR_TOPICS, SensorWindowProgress, wait_for_window)
from test_operation_sim_driver import capture_host, driver_module


def tick(second):
    message = Clock()
    message.clock.sec = second
    return message


@pytest.mark.parametrize('joint,clock', [(20, 19), (19, 20), (20, 20)])
def test_wait_uses_the_trigger_even_when_callbacks_progress_during_stage_flush(
        tmp_path, monkeypatch, joint, clock):
    module = driver_module()
    driver = module.OperationSimDriver
    folder = tmp_path/'observer'
    capture = ObserverFailureCapture(folder)
    progress = SensorWindowProgress()
    receipts = {}

    def refusal():
        raise RuntimeError('offline refusal')

    def stage(name, function):
        if name == 'failure_stationary_capture':
            driver.capture_clock(host, tick(22))
            capture.add('/joint_states', 'fixture', b'after', stamp_ns=22 * 10**9)
        return function()

    def wait(sensor, start_ns, duration, budget):
        assert sensor is progress and sensor.boundary_ns() == 22 * 10**9
        assert start_ns == 20 * 10**9 and duration == 5. and budget == 25.
        return dict(start_ns=start_ns, complete=True)

    host = SimpleNamespace(args=SimpleNamespace(failure_hold_s=25., box_count=None),
                           sensor_window_progress=progress, failure_capture=capture,
                           last_clock_ns=-1, clock_count=0, readiness=refusal, stage=stage,
                           sensor_diagnostics={}, domain=None, images={}, joint=None,
                           record=receipts.__setitem__, flush=lambda **kwargs: None,
                           capture_failure_state=lambda: [])
    host.hold_failure_capture = driver.hold_failure_capture.__get__(host)
    monkeypatch.setattr(module, 'wait_for_window', wait)
    for second in range(clock + 1):
        driver.capture_clock(host, tick(second))
    assert capture.record_count == 0
    capture.add('/joint_states', 'fixture', b'before', stamp_ns=joint * 10**9)
    assert driver.run(capture_host(module, host)) == 1
    post = json.loads(receipts['failure_capture_wait.json'])
    assert post['trigger_clock_ns'] == clock * 10**9
    summary = json.loads((folder/'summary.json').read_bytes())
    assert summary['complete'] and summary['trigger_source_ns'] == post['start_ns'] == 20 * 10**9
    rows = list(map(json.loads, (folder/'index.jsonl').read_text().splitlines()))
    assert [row['topic'] for row in rows] == ['/joint_states', '/clock', '/joint_states']
    row = rows[1]
    with (folder/'cdr.gzblocks').open('rb') as stream:
        stream.seek(row['offset'])
        raw = gzip.decompress(stream.read(row['stored_bytes']))
    assert deserialize_message(raw, Clock) == tick(clock)
    assert row['monotonic'] <= summary['trigger_monotonic_s'] <= rows[-1]['monotonic']


def test_clock_cannot_evade_the_existing_memory_budget(tmp_path):
    raw = serialize_message(tick(1))
    capture = ObserverFailureCapture(tmp_path/'observer', memory_limit=len(raw) - 1)
    capture.trigger(source_clock=(10**9, 'clock', raw))
    capture.close()
    summary = json.loads((capture.folder/'summary.json').read_bytes())
    assert summary['peak_memory_bytes'] <= capture.memory_limit
    assert summary['dropped_records'] == 1 and not summary['complete']


def test_dropped_sensor_sample_cannot_finish_the_window(tmp_path):
    progress = SensorWindowProgress()
    capture = ObserverFailureCapture(tmp_path/'observer', record_bytes_limit=1)
    host = SimpleNamespace(_capture_lock=threading.Lock(), failure_capture=capture,
                           _operation_capture=None, pickup_capture_active=False,
                           sensor_window_progress=progress)
    message = JointState()
    message.header.stamp.sec = 20
    driver_module().OperationSimDriver.capture_sensor(host, '/joint_states', JointState, message)
    assert capture.dropped == 1
    assert not progress.stamps['/joint_states']


@pytest.mark.parametrize('count,reason,freeze', [
    (None, 'CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES', True),
    (None, 'SEARCH_INCOMPLETE', False),
    (2, 'CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES', False)])
def test_prepare_refusal_freezes_before_response_write_and_slow_flush(
        tmp_path, monkeypatch, count, reason, freeze):
    module = driver_module()
    driver = module.OperationSimDriver
    now = 7.
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: now))
    capture = ObserverFailureCapture(tmp_path/'ring', clock=lambda: now)
    host = SimpleNamespace(args=SimpleNamespace(box_count=count), folder=tmp_path,
                           _capture_clock=tick(8), failure_capture=capture, cycles=[{}],
                           _record_lock=threading.RLock(), _record_bytes=0,
                           record_limit_bytes=1024**2, records=[])
    reply = Prepare.Response(success=False, reason=reason)
    client = SimpleNamespace(wait_for_service=lambda **kw: True, call_async=lambda request: reply)

    def future(result, *args):
        nonlocal now
        now = 8.
        return result

    def slow_write(name, message):
        nonlocal now
        if name == 'prepare_response':
            assert (capture.trigger_time == 8.) is freeze
            now = 12.
        return driver._record_locked(host, name, message)

    def flush():
        nonlocal now
        if len(host.records) == 2:
            now = 20.
            host._capture_clock = tick(20)

    host.future, host._record_locked, host.flush = future, slow_write, flush
    host.record = driver.record.__get__(host)
    host.bind_cycle_records = driver.bind_cycle_records.__get__(host)
    try:
        assert driver.call(host, client, Prepare.Request(), 'prepare') is reply
        record = host.records[-1]
        assert now == 20. and record['wall_monotonic'] == 12.
        assert (tmp_path/record['file']).read_bytes() == serialize_message(reply)
        if freeze:
            assert record['received_monotonic_s'] == capture.trigger_time == 8.
            assert capture.trigger_source_ns == 8 * 10**9
        else:
            assert 'received_monotonic_s' not in record and capture.trigger_time is None
    finally:
        capture.close()


@pytest.mark.parametrize('dt_ns', [5_000_000, 10_000_000])
@pytest.mark.parametrize('wakeup,complete', [(24., True), (25., True), (25.1, False)])
def test_last_callback_must_cover_inflight_tick_within_same_budget(monkeypatch, dt_ns, wakeup, complete):
    module = driver_module()
    progress = SensorWindowProgress()
    now = 0.
    for second in range(20, 26):
        progress.clock(second * 10**9)
        for topic in FAILURE_SENSOR_TOPICS:
            progress.add(topic)
    edge = 25 * 10**9 + dt_ns
    for topic in FAILURE_SENSOR_TOPICS[:-1]:
        progress.add(topic, edge)

    def step(delay):
        nonlocal now
        assert now == 0.
        now = wakeup
        progress.add(FAILURE_SENSOR_TOPICS[-1], edge)

    def wait(*args):
        return wait_for_window(*args, clock=lambda: now, step=step)

    monkeypatch.setattr(module, 'wait_for_window', wait)
    host = SimpleNamespace(args=SimpleNamespace(failure_hold_s=25.), sensor_window_progress=progress,
                           _prepare_received=0., record=lambda *args: None,
                           failure_capture=SimpleNamespace(trigger_source_ns=20 * 10**9))
    post = module.OperationSimDriver.hold_failure_capture(host)
    assert post['complete'] is complete and post['elapsed_wall_s'] == wakeup
    assert post['end_ns'] == 25 * 10**9 and post['wall_budget_s'] == 25.
