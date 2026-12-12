import json
from types import SimpleNamespace

from luggage_msgs.msg import DetectedLuggage
from luggage_perception.detector_support_capture import DetectorSupportCapture
from luggage_perception.geometry_window import StationaryGeometryWindow


def test_window_inputs_replay_the_accumulated_extent(tmp_path, monkeypatch):
    monkeypatch.setenv('ELFIN_SUPPORT_CAPTURE', str(tmp_path))
    capture = DetectorSupportCapture()
    window = StationaryGeometryWindow()
    errors = []
    identity = ('box', 2)
    support = SimpleNamespace(support_history_snapshot=lambda: (0.81, 0.82))
    for stamp, width in [(1, 0.51), (2, 0.48)]:
        msg = DetectedLuggage(width=width, depth=0.4, height=0.3)
        msg.header.frame_id = 'world'
        msg.header.stamp.nanosec = stamp
        estimate = window.observe(identity, stamp, (0., 0., 0.), 0., (width, 0.4, 0.3))
        capture.record_window(identity, msg, 0., estimate, support, errors.append)
    assert not errors
    assert estimate.dimensions[0] == 0.51
    rows = [json.loads(line) for line in (tmp_path/'body_history.jsonl').read_text().splitlines()]
    assert [row['dimensions'][0] for row in rows] == [0.51, 0.48]
    replay = StationaryGeometryWindow()
    for row in rows:
        assert row['frame_id'] == 'world' and row['identity'] == list(identity)
        assert row['support_history'] == [0.81, 0.82]
        result = replay.observe(tuple(row['identity']), row['stamp_ns'], row['center_xyz'],
                                row['yaw'], row['dimensions'])
        assert list(result.stamps_ns) == row['stamps_ns']
    assert result == estimate


def test_diagnostic_capture_is_optional_and_bounded(tmp_path, monkeypatch):
    capture = DetectorSupportCapture()
    errors = []
    monkeypatch.delenv('ELFIN_SUPPORT_CAPTURE', raising=False)
    capture.record_window(None, None, None, None, None, errors.append)
    assert not errors
    monkeypatch.setenv('ELFIN_SUPPORT_CAPTURE', str(tmp_path))
    monkeypatch.setattr(capture, 'MAX_HISTORY_ROWS', 0)
    capture.record_window(None, None, None, None, None, errors.append)
    assert errors == ['support geometry history limit reached']
    assert not (tmp_path/'body_history.jsonl').exists()


def test_existing_history_cannot_be_overwritten(tmp_path, monkeypatch):
    monkeypatch.setenv('ELFIN_SUPPORT_CAPTURE', str(tmp_path))
    path = tmp_path/'body_history.jsonl'
    path.write_text('previous run\n')
    errors = []
    pipeline = SimpleNamespace(support_history_snapshot=lambda: (0.81,))
    DetectorSupportCapture().record_window(
        ('box', 1), DetectedLuggage(), 0., SimpleNamespace(stamps_ns=(1,)), pipeline, errors.append)
    assert errors and 'capture failed' in errors[0]
    assert path.read_text() == 'previous run\n'
