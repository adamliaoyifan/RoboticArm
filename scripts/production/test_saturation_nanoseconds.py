"""Real recorder and physical release intervals at fractional second boundaries."""
import json

import pytest
from rclpy.serialization import serialize_message

import newton_clock as clock
from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_sim_runtime.sensor_window_progress import FAILURE_SENSOR_TOPICS, SensorWindowProgress
from test_saturation_window import JOINTS, NS, sample


SPAN = 10 * NS
PRE_EDGE = 128_020_000_000
POST_EDGE = 118_020_000_000


def record(folder, source, dt):
    """A fast topic at every step and slower streams at whole seconds."""
    now = 0.
    capture = ObserverFailureCapture(folder, clock=lambda: now)
    first = (source // NS - 11) * NS
    final = (source // NS + 11) * NS
    for stamp in range(first, final+dt, dt):
        second, offset = divmod(stamp, NS)
        now = (stamp + 1_000_000) / NS
        for topic in ((JOINTS,) if offset else FAILURE_SENSOR_TOPICS):
            msg = sample(topic, second)
            if topic == JOINTS:
                msg.header.stamp.nanosec = offset
            cls = type(msg)
            capture.add(topic, cls.__module__ + '.' + cls.__name__, serialize_message(msg), stamp_ns=stamp)
        if stamp == source:
            now = (source + 2_000_000) / NS
            capture.trigger(post_window_s=10.)
    capture.close()
    assert clock.read(folder/'summary.json')['complete']
    return dict(operation=True, begin=first/NS, close=(final/NS, final/NS+1))


def physical(ring, dt, delay):
    """The server journal entry can land on either side of the driver callback."""
    source = ring['source']
    server = source + delay*dt
    switch = source - 4*dt
    ring['feedback'] = dict(server_ns=server + 2_000_000, stamp=min(server, source))
    clock._bind_prefix_release(ring, dict(before_mask='held', mask='empty',
        switch=dict(sim_ns=switch), start_ns=switch+1, end_ns=switch+2))
    for stamp in range(switch, source+4*dt, dt):
        row = dict(sim_ns=stamp, dt_ns=dt, received_ns=stamp,
                   phase='HELD' if stamp == switch else 'RELEASED',
                   mask='held' if stamp == switch else 'empty')
        if clock._check_release_step(ring, row):
            return stamp
    raise AssertionError('release interval never closed')


@pytest.mark.parametrize('dt', [5_000_000, 10_000_000])
@pytest.mark.parametrize('source', [PRE_EDGE, POST_EDGE])
def test_each_side_of_one_tick_feedback_delay(tmp_path, source, dt):
    folder = tmp_path/'operation'
    args = record(folder, source, dt)
    ring = clock._check_prefix_ring(folder, **args)
    samples = {}
    clock._check_observer(folder, history=SensorWindowProgress(), samples=samples)
    joint_stamps = [t for t, rows in samples.items() if JOINTS in rows]
    assert joint_stamps == list(range(source-SPAN-dt, source+SPAN+2*dt, dt))
    assert (ring['earliest'], ring['latest']) == (source-dt, source+dt)
    for delay in (-1, 0, 1):
        assert physical(ring, dt, delay) == source + (max(0, delay)+1)*dt
    for delay, error in [(-2, 'PREHISTORY'), (2, 'POSTHISTORY')]:
        with pytest.raises(ValueError, match='OBSERVER_PREFIX_'+error):
            physical(ring, dt, delay)


@pytest.mark.parametrize('fault', ['cutoff', 'deadline', 'old_float_deadline', 'missing_right'])
def test_one_nanosecond_changes_cannot_supply_a_bracket(tmp_path, fault):
    folder = tmp_path/'operation'
    source = PRE_EDGE if fault == 'cutoff' else POST_EDGE
    args = record(folder, source, 10_000_000)
    index = folder/'index.jsonl'
    rows = list(clock._rows(index))
    joint = [r for r in rows if r['topic'] == JOINTS]
    if fault == 'cutoff':
        joint[1]['source_stamp_ns'] -= 1
    elif fault == 'deadline':
        joint[-2]['source_stamp_ns'] += 1
    elif fault == 'old_float_deadline':
        summary = clock.read(folder/'summary.json')
        summary['post_deadline_source_s'] = 128.01999999999998
        (folder/'summary.json').write_text(json.dumps(summary))
    else:
        rows.remove(joint[-1])
    index.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    with pytest.raises(ValueError, match='OBSERVER_PREFIX_'):
        clock._check_prefix_ring(folder, **args)
