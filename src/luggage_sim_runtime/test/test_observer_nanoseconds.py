"""An exact endpoint is inside the window. Its immediate neighbour brackets it."""
import json

import pytest

from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture


SPAN = 10_000_000_000


def stamps(folder):
    with (folder/'index.jsonl').open() as index:
        return [r['source_stamp_ns'] for r in map(json.loads, index) if r['topic'] == '/joint_states']


@pytest.mark.parametrize('source', [118_020_000_000, 128_020_000_000, 2**53+1])
def test_fork_retains_exact_left_and_right_neighbours(tmp_path, source):
    recorder = ObserverFailureCapture(tmp_path/'early')
    topic = '/joint_states'
    cutoff = source - SPAN
    for stamp in (cutoff-2, cutoff-1, cutoff, source):
        recorder.add(topic, 'fixture', b'pre', stamp_ns=stamp)
    terminal = recorder.fork_window(tmp_path/'terminal')
    try:
        for ring in (recorder, terminal):
            ring.trigger(post_window_s=10.)
            deadline = source + SPAN
            assert ring.add(topic, 'fixture', b'exact', stamp_ns=deadline)
            assert topic not in ring.post_brackets
            assert ring.add(topic, 'fixture', b'right', stamp_ns=deadline+1)
            assert topic in ring.post_brackets
            assert not ring.add(topic, 'fixture', b'outside', stamp_ns=deadline+2)
    finally:
        terminal.close()
        recorder.close()
    for ring in (recorder, terminal):
        assert stamps(ring.folder) == [cutoff-1, cutoff, source, deadline, deadline+1]
        summary = json.loads((ring.folder/'summary.json').read_bytes())
        assert summary['complete'] and summary['post_deadline_source_s'] == deadline / 10**9
        assert summary['outside_post_window_records'] == 1


def test_first_dynamic_after_trigger_sets_the_source_interval(tmp_path):
    source = 118_020_000_000
    recorder = ObserverFailureCapture(tmp_path/'empty')
    try:
        recorder.trigger(post_window_s=10.)
        assert recorder.add('/tf_static', 'fixture', b'static', persistent=True, stamp_ns=0)
        for stamp in (source, source+SPAN, source+SPAN+1):
            assert recorder.add('/joint_states', 'fixture', b'dynamic', stamp_ns=stamp)
    finally:
        recorder.close()
    assert stamps(recorder.folder) == [source, source+SPAN, source+SPAN+1]
