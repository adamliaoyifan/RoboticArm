"""Behavioral exit controls; no sleeping or live nodes."""
import json
from types import SimpleNamespace as NS
import pytest
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_mapping.source import OperationMapSource


def source(stamp):
    return OperationMapSource('scene', 'hull', 1, 1, stamp, stamp, 'a'*64, 'ros', 1, 'b'*64)


def integrated(previous, minimum, after, timeout):
    return NS(observed_revision=after+1, record=lambda: dict(revision=after+1))


def fixture(monkeypatch, *, stamp=11, cancel=False, deadline=10., captures=()):
    import luggage_planning.joint_operation.post_place_explore as module
    monkeypatch.setattr(module.time, 'monotonic', lambda: 1.)
    initial = NS(source=source(stamp), accepted=True)
    queue = iter(captures)
    records = []
    ports = NS(released=True, release_stamp_ns=5, deadline=deadline,
               map_port=NS(wait_for_integration=integrated),
               cancelled=lambda: cancel, capture=lambda **kw: next(queue))
    def target(snapshot):
        ports.last_release_coverage = dict(accepted=snapshot.accepted)
        return snapshot.accepted, 1
    ports.observed_target = target
    explorer = object.__new__(PostPlaceExplorer)
    explorer.ports, explorer.max_views = ports, 3
    explorer.completion_policy = 'top_fresh'
    def forbidden(*args):
        raise AssertionError('early acceptance must not require side/camera/motion work')
    explorer.camera_geometry = explorer.side_samples = explorer.move = forbidden
    explorer.record = lambda name, data: records.append((name, json.loads(data)))
    return explorer, initial, records


def completion(records):
    rows = [value for name, value in records if name=='explore_side_completion.json']
    assert len(rows)==1
    return rows[0]


def test_fresh_top_no_camera_no_side_work(monkeypatch):
    explorer, initial, records = fixture(monkeypatch)
    assert explorer.observe(initial, 10) is initial
    receipt = completion(records)
    assert receipt['executed_views']==0
    assert receipt['remaining_side_samples'] is None
    assert not receipt['side_samples_evaluated']
    assert receipt['exit_reason']=='TOP_ACCEPTED_FRESH'


def test_stale_top_refreshes_without_motion(monkeypatch):
    latest = NS(source=source(11), accepted=True)
    explorer, initial, records = fixture(monkeypatch, stamp=6, captures=[latest])
    assert explorer.observe(initial, 10) is latest
    assert completion(records)['last_integrated_stamp_ns']==11


def test_stale_top_cannot_authorize(monkeypatch):
    stale = NS(source=source(6), accepted=True)
    explorer, initial, records = fixture(monkeypatch, stamp=6, captures=[stale]*3)
    with pytest.raises(ValueError, match='FRESH_OBSERVATION_UNAVAILABLE'):
        explorer.observe(initial, 10)
    assert completion(records)['executed_views']==0


@pytest.mark.parametrize('cancel,deadline,reason', [
    (True,10.,'POST_PLACE_CANCELLED'), (False,0.,'POST_PLACE_DEADLINE')])
def test_stopped_cannot_adopt_fresh_snapshot(monkeypatch,cancel,deadline,reason):
    explorer, initial, records = fixture(monkeypatch,cancel=cancel,deadline=deadline)
    with pytest.raises(ValueError,match=reason):explorer.observe(initial,10)
    assert completion(records)['exit_reason']==reason


def test_capture_failure_has_receipt(monkeypatch):
    explorer, initial, records = fixture(monkeypatch,stamp=6)
    with pytest.raises(StopIteration):explorer.observe(initial,10)
    assert completion(records)['executed_views']==0
