"""The preview carries one measured acquisition before seal decisions."""
import threading
from types import SimpleNamespace as NS

import pytest
from rclpy.serialization import serialize_message, deserialize_message
from luggage_msgs.msg import BoxTopEstimate, YoloDetections, YoloBox
from luggage_perception.box_top_output import TopAcquisition, fill_top_message


def inputs():
    yolo = YoloDetections(generation=4, frame_seq=17, detections=[YoloBox()])
    yolo.header.frame_id = 'camera'
    yolo.header.stamp.sec = 3
    top = NS(center_xy=[0.1, 0.2], top_z=0.3, plane_basis=(None, None, [0, 0, 1]),
             width=0.6, depth=0.4, yaw=0.25, yaw_valid=True, confidence=0.9)
    return yolo, TopAcquisition(top, None, yolo, None, None, None, False, None, None)


def test_round_trip_geometry_without_instance_is_read_only():
    yolo, data = inputs()
    msg = fill_top_message(BoxTopEstimate(), yolo, yolo.header, 'world', data, 0.5)
    received = deserialize_message(serialize_message(msg), BoxTopEstimate)
    assert received.valid and not received.instance_id
    assert received.generation == 4 and received.frame_seq == 17
    assert received.header.frame_id == 'world' and received.yolo_optical_frame == 'camera'
    assert received.header.stamp == yolo.header.stamp
    assert (received.center.z, received.width, received.normal.z) == (0.3, 0.6, 1.0)


@pytest.mark.parametrize('case', ['ambiguous', 'stale', 'nonfinite', 'low', 'missing'])
def test_bad_geometry_never_emits_valid_top(case):
    yolo, data = inputs()
    header = yolo.header
    if case == 'ambiguous':
        yolo.detections.append(YoloBox())
    elif case == 'stale':
        header = YoloDetections().header
    elif case == 'nonfinite':
        data.top.top_z = float('nan')
    elif case == 'low':
        data.top.confidence = 0.1
    else:
        data = 'NO_DEPTH'
    msg = fill_top_message(BoxTopEstimate(), yolo, header, 'world', data, 0.5)
    assert not msg.valid and msg.reason and msg.center.z == 0


def test_preview_precedes_blocked_seal_and_keeps_empty_candidates(monkeypatch):
    from src.luggage_perception.scripts import luggage_detector_node as detector
    cls = detector.LuggageDetector
    yolo, data = inputs()
    entered, release = threading.Event(), threading.Event()
    previews, results = [], []
    def block(*args, **kwargs):
        entered.set()
        assert release.wait(2)
    from detector_fixture import detector_stub
    node = detector_stub(cls)
    node._top_pub = NS(publish=previews.append)
    node._world_frame, node._min_confidence = 'world', 0.5
    node._observations, node._timing = None, {}
    node._camera, node._use_semantic = NS(epoch=1), False
    node._suction_evaluator = NS(update=block, copy_output=lambda: NS(accepted=()))
    monkeypatch.setattr(cls, '_prepare_top', lambda *args: data)
    thread = threading.Thread(target=lambda: results.append(
        node._estimate_dynamic_top(yolo, yolo, None, 3.0, inputs=node._snapshot(yolo, yolo))))
    thread.start()
    try:
        assert entered.wait(2)
        assert len(previews) == 1 and previews[0].valid
        assert not results
    finally:
        release.set()
        thread.join(2)
    assert results[0][1].accepted == ()
    node._publish_top(yolo, yolo, data, 0)
    assert len(previews) == 1
