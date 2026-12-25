"""Offline refusal timing with a real CDR ring and independently timed steps."""
from hashlib import sha256

import pytest
from rclpy.serialization import serialize_message

import newton_clock as clock
from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS
from test_saturation_window import (
    COLOR, DEPTH, DQ, FRAME, K, NS, PIXELS, Q, TF, URDF, check, clock_witness, receipt, sample)


def refusal_window(tmp_path, dt, fault):
    driver = tmp_path/'operation/driver'
    driver.mkdir(parents=True)
    now = 0.
    ring = ObserverFailureCapture(driver/'observer_failure', clock=lambda: now)
    first = 9 if fault in ('response_lag', 'before_pickup') else 10
    for stamp in [*range(first * NS, 26 * NS, NS), 25 * NS + dt]:
        second, fraction = divmod(stamp, NS)
        now = stamp / NS - .0005
        for topic in FAILURE_SENSOR_TOPICS:
            if fraction and fault == 'missing_tail' and topic == DEPTH:
                continue
            msg = sample(topic, second)
            if topic == TF:
                for transform in msg.transforms:
                    transform.header.stamp.nanosec = fraction
            else:
                msg.header.stamp.nanosec = fraction
            ring.add(topic, type(msg).__module__ + '.' + type(msg).__name__,
                     serialize_message(msg), stamp_ns=stamp)
        if stamp == 20 * NS:
            now = 20.
            ring.trigger(source_clock=clock_witness())
    ring.close()
    post = dict(receipt(), started_monotonic_s=20.5, finished_monotonic_s=25.5,
                elapsed_wall_s=5., latest_clock_ns=25 * NS + dt)
    if fault == 'late_tail':
        post.update(finished_monotonic_s=25., elapsed_wall_s=4.5, latest_clock_ns=25 * NS)
    window = check(driver, 1, post=post)
    window['tf_fk'] = clock._ObserverFK(URDF)
    return window


@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
@pytest.mark.parametrize('fault,expected', [
    ('healthy', None), ('response_lag', None), ('inflight', None),
    ('before_pickup', 'OBSERVER_REFUSAL_PREHISTORY'), ('missing_tail', 'OBSERVER_REFUSAL_POST'),
    ('late_tail', 'OBSERVER_REFUSAL_POST'), ('before_server', 'OBSERVER_SERVER_REFUSAL'),
    ('server_at_8', 'OBSERVER_REFUSAL_PREHISTORY'), ('one_tick_late', 'OBSERVER_REFUSAL_PREHISTORY'),
    ('before_driver', 'OBSERVER_PREPARE'), ('after_driver', 'OBSERVER_PREPARE'),
    ('missing_server', 'OBSERVER_SERVER_REFUSAL'), ('missing_receipt', 'FAILURE_WAIT_TIME')])
def test_retimed_driver_cannot_move_the_server_refusal(tmp_path, dt, fault, expected):
    window = refusal_window(tmp_path, dt, fault)
    inflight = fault in ('inflight', 'missing_tail', 'late_tail')
    server = 20 * NS - (2_000_000 if inflight else 500_000)
    server = {'before_server': 20 * NS + 1, 'one_tick_late': 20 * NS - dt,
              'response_lag': 20 * NS - dt, 'before_pickup': 20 * NS - dt,
              'server_at_8': 8 * NS, 'missing_server': None}.get(fault, server)
    response = dict(file='reply', received_monotonic_s=20., wall_monotonic=20.01)
    if fault == 'before_driver':
        response['received_monotonic_s'] = 20.005
    if fault == 'after_driver':
        response['received_monotonic_s'] = 8.
    if fault == 'missing_receipt':
        response.pop('received_monotonic_s')
    stages = [dict(stage='box2_prepare', begin=6., elapsed_s=14.1, outcome='refused',
                   reason=clock.SATURATION_REASON), dict(begin=20.3)]
    facts = dict(stages=stages, reason=clock.SATURATION_REASON, records=[response],
                 cycles=[dict(index=2, end=20.2, prepare_records=['reply'])])
    frame = dict(frame_id=FRAME, k=K, rgb_sha256=sha256(PIXELS[COLOR]).hexdigest(),
                 depth_sha256=sha256(PIXELS[DEPTH]).hexdigest())

    def replay():
        pickup = 20 * NS if fault == 'before_pickup' else 7 * NS
        clock._check_refusal_trigger(window, facts, dict(sim_ns=pickup), server)
        for stamp in range(dt, 25 * NS + 2 * dt, dt):
            received = stamp - 1_000_000
            if inflight:
                received -= min(dt, stamp // 2)
            row = dict(sim_ns=stamp, dt_ns=dt, received_ns=received, q=Q, dq=DQ)
            clock._check_observer_step(window, row, dict(frame, exposure_ns=stamp))

    if expected:
        with pytest.raises(ValueError, match=expected):
            replay()
    else:
        replay()
        assert window['clock_seen'] and not window['samples']
