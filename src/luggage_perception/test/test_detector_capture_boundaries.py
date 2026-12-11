from types import SimpleNamespace as NS

import numpy as np

from luggage_perception.detector_frame_capture import DetectorFrameCapture
from luggage_perception.platform_free_pipeline import PlatformFreeDetector
from luggage_perception.top_support_estimator import SupportPlaneEstimate


def test_history_snapshot_cannot_change_pipeline_state():
    pipeline = PlatformFreeDetector(stability_window=2)
    pipeline._stability.update(SupportPlaneEstimate(.86))
    saved = pipeline.support_history_snapshot()
    assert saved == (.86,)
    pipeline.reset()
    assert saved == (.86,)
    assert pipeline.support_history_snapshot() == ()
    assert pipeline.support_history_status() == (0, 2)


def test_frame_capture_preserves_stamp_and_missing_components(monkeypatch):
    from luggage_perception import ros_message_adapters as adapters
    from sensor_msgs_py import point_cloud2
    rows = []
    capture = DetectorFrameCapture(lambda message: rows.append(message))
    capture._frame_capture = NS(already_pinned=lambda *args: False,
        consume=lambda *args, **kwargs: rows.append((args, kwargs)))
    monkeypatch.setattr(point_cloud2, 'read_points', lambda *args, **kwargs: [])
    capture.record(yolo_msg=NS(generation=2, instance_id='box', detections=[]),
        cloud_msg=NS(), cloud_key=(4, 5), fields={'n_cargo_points': 7},
        n_det=1, inst_px=0, ambiguous=False, box_id='fallback',
        inst_msg=None, depth_msg=None, label_msg=None, rgb=np.ones((1, 1, 3)), intr=None)
    args, kwargs = rows[0]
    assert args[:3] == (4_000_000_005, {'generation': 2, 'instance_id': 'box'}, 'control')
    assert args[4] == {'instance_mask': 'not_in_buffer_at_consume',
        'depth': 'not_in_buffer_at_consume', 'label_map': 'not_in_buffer_at_consume',
        'intrinsics': 'no_camera_info', 'cloud': 'empty_cloud'}
    assert np.array_equal(args[3]['rgb'], np.ones((1, 1, 3)))
