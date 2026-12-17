"""Exercise the real service failure branches that previously killed the node."""
import importlib.util
from pathlib import Path
from types import MethodType, SimpleNamespace

import pytest


@pytest.fixture
def detector_class():
    path = Path(__file__).parents[1] / 'scripts/luggage_detector_node.py'
    spec = importlib.util.spec_from_file_location('detector_failure_response', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.LuggageDetector


@pytest.mark.parametrize('no_patch', [False, True])
def test_failure_response_returns_without_raising(detector_class, no_patch):
    from luggage_msgs.msg import DetectedLuggage
    detected = DetectedLuggage() if no_patch else None
    if detected is not None:
        detected.top_surface_valid = True
    from detector_fixture import detector_stub
    fake = detector_stub(detector_class,
        _wait_suitcase_view=lambda: True, _wait_instance_ready=lambda: True,
        _detect_from_window_with_retries=lambda: (detected, .8),
        _use_semantic=True, _top_surface_mode='dynamic',
        _last_failure_reason='DETECT_SUPPORT_UNOBSERVABLE',
        _last_plane_detail='preserved measured failure',
        _report_read=lambda *args: None,
        get_logger=lambda: SimpleNamespace(warning=lambda text: None))
    fake._failure_message = MethodType(detector_class._failure_message, fake)
    response = detector_class.handle_detect(fake, None, None)
    assert not response.success
    expected = 'DETECT_NO_SEALABLE_PATCH' if no_patch else 'DETECT_SUPPORT_UNOBSERVABLE'
    assert response.message == expected + ': preserved measured failure'
    assert len(response.luggage) == int(no_patch)


def test_implicit_stale_reason_keeps_age_diagnostic(detector_class):
    fake = SimpleNamespace(_last_failure_reason='DETECT_STALE_CLOUD',
                           _last_cloud_age_sec=2., _cloud_max_age=1.)
    assert detector_class._failure_message(fake) == 'DETECT_STALE_CLOUD (age=2.00s max=1.0s)'


@pytest.mark.parametrize('success', [True, False])
def test_diagnostics_cannot_change_lifecycle_or_read_history(detector_class, success):
    """The full second-load regression exercises both threads in test_detector_session."""
    reports = []
    publisher = SimpleNamespace(publish=reports.append)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=12345), clock_type='ros')
    worker = SimpleNamespace(
        _workers=SimpleNamespace(queue=SimpleNamespace(trace_snapshot=list)),
        get_clock=lambda: clock,
        _last_cloud_stamp_sec=None, _status_data=dict, _filter_stats={}, _box_generation=1,
        _box_id='first', _support_mode="auto", _last_selected_stamp=None, _auth_reads=[],
        _diag_pub=publisher, _latest_pub=publisher)
    detector_class._publish_diagnostics(worker, 'perception', success, .9, 'ok' if success else 'miss')
    assert len(reports) == 2
    assert worker._auth_reads == []
    assert not hasattr(worker, "_stopping")


def test_continuous_detect_reads_next_completed_frame_after_rgb_update(detector_class):
    import numpy as np
    from detector_fixture import detector_stub
    from luggage_msgs.msg import DetectionFrame
    from luggage_perception.detection_temporal_gate import SuitcaseViewWait
    from luggage_perception.locked_stamp_window import LockedStampWindow

    wait = SuitcaseViewWait(stable_frames=1)
    wait.note_box_id('next', np.zeros((48, 64, 3), np.uint8))
    window = LockedStampWindow()
    previous = DetectionFrame()
    previous.header.stamp.sec = 1
    window.push_ns(10**9, previous)
    current = DetectionFrame(pca_valid=True, pca_confidence=.95, pca_reason='ok')
    current.header.stamp.sec = 2
    current.box.header = current.header

    def deliver(stamp, timeout):
        assert stamp == 10**9 and 0. < timeout <= .5
        window.push_ns(2*10**9, current)
        return True

    node = detector_stub(
        detector_class, _suitcase_update_timeout=1., _view_wait=wait,
        _latest_rgb=np.full((48, 64, 3), 255, np.uint8), _frame_window=window,
        _use_semantic=True, _box_epoch_seen=False, _top_surface_mode='legacy',
        _estimate_retry_count=0, _estimate_retry_period=.1, _wait_newer_frame=deliver,
        _report_read=lambda *args: None, get_logger=lambda: SimpleNamespace(error=lambda text: None))
    response = node.handle_detect(None, None)
    assert response.success, response.message
    assert response.luggage[0].header.stamp.sec == 2
