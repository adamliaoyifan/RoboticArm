"""Replay the R05 sensor stall with a monotonic clock independent of map time."""
from dataclasses import replace
import json
from types import SimpleNamespace as NS

import pytest

from luggage_mapping.source import OperationMapSource
from luggage_planning.joint_operation import post_place_explore as explore


@pytest.fixture
def stalled(monkeypatch):
    source = OperationMapSource('scene', 'geometry', '1', 9706, 15264, 776700000000,
                                'a'*64, 'ros', 2, 'b'*64)
    fresh = replace(source, observed_revision=15265, last_integrated_stamp_ns=776800000000)
    state = NS(now=0., acquisition=8.09, receipts=True, stopped=False, captures=[],
               records=[], stale=source, fresh=fresh, settled=776720000000)
    monkeypatch.setattr(explore, 'time', NS(monotonic=lambda: state.now))

    def wait(previous, minimum, after, timeout):
        assert 0 < timeout <= .05
        state.now += timeout
        if state.receipts and state.now >= state.acquisition:
            return NS(observed_revision=after+1, record=lambda: dict(revision=after+1))
        return None

    def capture(*, deadline):
        assert deadline <= state.ports.deadline
        state.captures.append(state.now)
        return NS(source=state.stale if state.now < state.acquisition else state.fresh)

    state.ports = NS(release_stamp_ns=488580000000, deadline=60., cancelled=lambda:state.stopped,
                     capture=capture, map_port=NS(wait_for_integration=wait))
    state.run = lambda: explore.fresh_observation(state.ports, state.settled, source,
        record=lambda name, data: state.records.append(json.loads(data)))
    return state


@pytest.mark.parametrize('receipts', [True, False])
def test_r05_delayed_acquisition_even_with_dropped_receipt(stalled, receipts):
    stalled.receipts = receipts
    captured, index = stalled.run()
    assert captured.source == stalled.fresh
    assert captured.source.map_revision == stalled.stale.map_revision
    assert index == 1 and len(stalled.captures) == 2
    assert stalled.captures[0] >= 6.
    assert 8.09 <= stalled.now <= (8.14 if receipts else 12.01)
    assert len(stalled.records[0]['captures']) == 2


def test_paused_sensor_and_equal_release_are_bounded(stalled):
    stalled.ports.release_stamp_ns = stalled.stale.last_integrated_stamp_ns
    stalled.settled = stalled.ports.release_stamp_ns
    stalled.acquisition = float('inf')
    with pytest.raises(ValueError, match='FRESH_OBSERVATION_UNAVAILABLE'):
        stalled.run()
    assert stalled.captures == pytest.approx([6., 12., 18.])


@pytest.mark.parametrize('during', ['wait', 'capture', 'deadline'])
def test_interrupts_after_each_blocking_operation(stalled, during):
    stalled.acquisition = 0.
    def stop(**kwargs):
        stalled.stopped = True
        return NS(source=stalled.fresh)

    if during == 'wait':
        stalled.ports.map_port.wait_for_integration = lambda *_: stop()
    elif during == 'capture':
        stalled.ports.capture = stop
    else:
        stalled.ports.deadline = .1
        stalled.ports.capture = lambda **kw: setattr(stalled, 'now', .1)
    with pytest.raises(ValueError, match='DEADLINE' if during == 'deadline' else 'CANCELLED'):
        stalled.run()
    assert not stalled.captures


@pytest.mark.parametrize('change', [dict(epoch='2'), dict(config_digest='f'*64)])
def test_receipt_cannot_authorize_replaced_snapshot(stalled, change):
    stalled.acquisition = 0.
    stalled.fresh = replace(stalled.fresh, **change)
    with pytest.raises(ValueError, match='SOURCE_CHANGED'):
        stalled.run()
    assert len(stalled.captures) == 1
