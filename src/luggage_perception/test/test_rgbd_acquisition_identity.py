"""Epoch-scale ROS stamps must survive pairing, queuing and exact joins."""
from collections import deque
import importlib.util
from pathlib import Path
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo

from luggage_perception import ros_message_adapters as adapters
from luggage_perception.detection_frame_join import ExactStampJoin
from luggage_perception.locked_stamp_window import LockedStampWindow
from luggage_perception.motion_stability_filter import MotionStabilityGate
from luggage_perception.platform_free_pipeline import GeometryStatusGate
from luggage_perception.segmenter_ingest import SegmenterIngest
from luggage_perception.sensor_preprocessor import SensorPreprocessor
from luggage_perception.sensor_types import DepthFrame, JointSample, RgbFrame
from luggage_perception.stamp_ring_buffer import CameraTimeline


BASE = 1_797_038_500_987_654_321
FRAME = "d555_color_optical_frame"


def node_type(name, cls):
    path = Path(__file__).parents[1] / 'scripts' / (name + '_node.py')
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return getattr(mod, cls)


def stamp(ns):
    sec, nano = divmod(ns, 10**9)
    return Time(sec=sec, nanosec=nano)


def frames(rgb_ns=BASE, delta=0):
    rgb = RgbFrame(1, FRAME, image=np.zeros((4, 8, 3), dtype=np.uint8))
    depth = DepthFrame(1, FRAME, depth=np.full((4, 8), 800, dtype=np.uint16))
    return (adapters.rgb_frame_from_msg(adapters.image_msg_from_frame(rgb, stamp(rgb_ns))),
            adapters.depth_frame_from_msg(adapters.depth_msg_from_frame(depth, stamp(rgb_ns + delta))))


def calibration(ns):
    info = CameraInfo(width=8, height=4)
    info.header.stamp, info.header.frame_id = stamp(ns), FRAME
    info.k = [120., 0., 4., 0., 120., 2., 0., 0., 1.]
    return adapters.camera_info_frame_from_msg(info)


def preprocessor(motion=False):
    return SensorPreprocessor(
        camera_pair_tolerance_sec=.05, camera_wait_deadline_sec=.15,
        motion_gate=MotionStabilityGate(joint_names=['j1'], enabled=motion))


def pair(core, base=BASE, delta=0):
    rgb, depth = frames(base, delta)
    core.update_camera_info(calibration(base), slots=('color',))
    core.update_camera_info(calibration(base + delta), slots=('depth',))
    core.update_depth(depth)
    return core.update_rgb(rgb)


def published_products(obs):
    cls = node_type('sensor_preprocessor', 'SensorPreprocessorNode')
    sent = {}
    def publisher(name):
        return SimpleNamespace(publish=lambda msg: sent.update({name: msg}),
                               get_subscription_count=lambda: 1)
    node = SimpleNamespace(
        _pub_color=publisher("color"), _pub_depth=publisher("depth"),
        _pub_color_info=publisher("color_info"), _pub_depth_info=publisher("depth_info"),
        _d1_bytes={"color": 0, "depth": 0}, _frame_scene_revision="",
        _d1_note=lambda *args: None)
    cls._publish_observation(node, obs)
    return sent


@pytest.mark.parametrize('delta', [
    0, 1, -1, 4_999_999, 5_000_000, 5_000_001, 49_999_999, 50_000_000, 50_000_001,
])
def test_publication_uses_each_exposure_and_current_pair_limits(delta):
    core = preprocessor()
    obs = pair(core, delta=delta)
    if abs(delta) > 50_000_000:
        assert obs is None
        return
    assert obs.flags.paired_exact == (delta == 0)
    assert obs.flags.geometry_ok == (abs(delta) <= 5_000_000)
    assert obs.depth_dt == abs(delta) / 1e9
    assert obs.color_info.stamp_key == adapters.stamp_key(stamp(BASE))
    assert obs.depth_info.stamp_key == adapters.stamp_key(stamp(BASE + delta))
    sent = published_products(obs)
    for name in ("color", "depth", "color_info", "depth_info"):
        header = sent[name].header
        assert header.frame_id == FRAME
        assert header.stamp == stamp(BASE + (delta if name.startswith("depth") else 0))
    join = ExactStampJoin()
    join.push_left(adapters.stamp_key(sent["color"].header.stamp), "mask")
    hit = join.push_right(adapters.stamp_key(sent["depth"].header.stamp), "depth")
    assert (hit is not None) == (delta == 0)


def test_status_stays_bound_to_queued_observation_and_rollback_clears_it():
    cls = node_type('sensor_preprocessor', 'SensorPreprocessorNode')
    core = preprocessor()
    node = SimpleNamespace(_core=core, _seen_epoch=0, _emit_queue=deque(maxlen=4))
    first = pair(core, delta=1)
    cls._handle(node, first)
    second = pair(core, BASE + 100_000_000)
    status = core.diagnostics(observation=first)
    assert second.flags.paired_exact
    assert status['primary_stamp_nanosec'] == BASE % 10**9
    assert status['rgb_stamp_nanosec'] == BASE % 10**9
    assert status['depth_stamp_nanosec'] == BASE % 10**9 + 1
    assert not status["flags"]["paired_exact"]
    gate = GeometryStatusGate()
    gate.update(status)
    assert not gate.evaluate(*first.stamp_key)[0]
    gate.update(core.diagnostics())
    assert gate.evaluate(*second.stamp_key)[0]
    cls._handle(node, core.update_rgb(frames(BASE - 10**9)[0]))
    assert not node._emit_queue and core.copy_output() is None
    assert core.camera_epoch == 1
    gate.update(core.diagnostics())
    assert not gate.evaluate(*second.stamp_key)[0]


def test_moving_and_missing_or_mismatched_calibration():
    core = preprocessor(motion=True)
    for i in range(8):
        t = BASE / 1e9 - (7-i)*.1
        core.update_joint_state(JointSample(t, ('j1',), np.array([.2 if i == 7 else 0.]),
                                            np.array([0.])))
    obs = pair(core)
    assert obs.flags.motion_too_large and not obs.flags.geometry_ok
    core = preprocessor()
    rgb, depth = frames()
    core.update_camera_info(calibration(BASE), slots=('color',))
    core.update_depth(depth)
    assert core.update_rgb(rgb) is None
    core.update_rgb(frames(BASE + 200_000_000)[0])
    assert core.missing_depth_camera_info == 1
    core = preprocessor()
    core.update_camera_info(calibration(BASE))
    depth.frame_id = 'other_optical'
    core.update_depth(depth)
    assert core.update_rgb(rgb) is None
    assert core.last_rejection_reason() == 'acquisition_frame_mismatch'


def test_segmenter_and_detector_windows_keep_adjacent_keys():
    ingest, window = SegmenterIngest(), LockedStampWindow()
    for offset in (0, 1):
        ns = BASE + offset
        rgb, _ = frames(ns)
        obs = ingest.assemble(rgb)
        assert obs.stamp_key == divmod(ns, 10**9)
        window.push_ns(ns, offset)
    assert len(ingest._ring) == len(window) == 2
    window.push_ns(BASE, 'out-of-order')
    assert window.latest_ns() == (BASE + 1, 1)
    assert adapters.acquisition_stamp(None, 12.125) == stamp(12_125_000_000)


def test_rollback_is_per_stream_and_disarms_unfinished_joins():
    timeline = CameraTimeline()
    assert not timeline.observe("mask", BASE)
    assert not timeline.observe("depth", BASE + 1_000_000_000)
    assert not timeline.observe("mask", BASE + 1)
    assert not timeline.observe("mask", BASE - 249_999_999)
    assert timeline.observe("mask", BASE - 250_000_000)
    cls = node_type('semantic_point_filter', 'SemanticPointFilterNode')
    from detector_fixture import detector_stub
    node = detector_stub(cls)
    node._camera = CameraTimeline()
    node._counts = {}
    node._tracker = SimpleNamespace(reset=lambda: None)
    node._depths, node._masks, node._instances = ({1: True} for _ in range(3))
    node._note_camera_stamp('depth', (2, 0))
    node._note_camera_stamp('depth', (1, 0))
    assert not (node._depths or node._masks or node._instances)


def test_detector_discards_a_join_from_a_previous_box():
    cls = node_type('luggage_detector', 'LuggageDetector')
    from detector_fixture import detector_stub
    node = detector_stub(cls)
    node._use_semantic = node._box_epoch_seen = True
    node._box_id, node._box_generation = "next", 2
    node._camera = CameraTimeline()
    old = SimpleNamespace(generation=1, instance_id="previous")
    cloud = SimpleNamespace(header=SimpleNamespace(stamp=(1,0)))
    node._emit_joined(node._snapshot(old, cloud))
    assert not node._current_instance(SimpleNamespace(generation=2, instance_id="previous"))
    current = SimpleNamespace(generation=2, instance_id="next")
    def switch_during_fit(*args, **kwargs):
        node._box_generation += 1
        return {}, None, {}
    node._measure = switch_during_fit
    node._emit_joined(node._snapshot(current, cloud))
