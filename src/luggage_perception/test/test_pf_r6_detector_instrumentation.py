#!/usr/bin/env python3
"""Focused PF-R6 detector instrumentation tests without a ROS node."""

import importlib.util
import os
import threading
import unittest
from collections import OrderedDict
from types import SimpleNamespace
from unittest import mock

import numpy as np


def _load_detector_module():
    script = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "scripts", "luggage_detector_node.py")
    spec = importlib.util.spec_from_file_location(
        "luggage_detector_node_under_test", script)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _stamp(sec, nanosec):
    from builtin_interfaces.msg import Time

    stamp = Time()
    stamp.sec = int(sec)
    stamp.nanosec = int(nanosec)
    return stamp


def _cloud(sec, nanosec, frame_id="camera"):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=_stamp(sec, nanosec), frame_id=frame_id))


class TestPfR6LazyRawLookup(unittest.TestCase):

    def setUp(self):
        self.mod = _load_detector_module()
        from detector_fixture import detector_stub
        from luggage_perception import ros_detector_measurement as measurement
        self.measurement = measurement
        self.node = detector_stub(self.mod.LuggageDetector)
        self.node._last_raw_lookup = {}
        self.node._cloud_data_frame = ""
        self.node._world_frame = "world"
        self.node._tf_buffer = object()
        # PF-R9 g2: the lazy lookup deprojects aligned depth locally.
        self.node._support_stride = 1
        from luggage_perception.semantic_point_filter import CameraIntrinsics
        self.node._inputs.intrinsics = CameraIntrinsics(
            fx=1.0, fy=1.0, cx=0.0, cy=0.0, width=2, height=2)
        self.node._scratch_lock = threading.Lock()
        self.node._scratch_buffers = {}
        self.node._last_tf_error = ""
        self.warnings = []
        self.node._warn_throttled = self.warnings.append

    def test_raw_lookup_rejects_neighbor_stamp(self):
        self.node._inputs.add_image((10, 0), _cloud(10, 0))

        result = self.node._support_points(self._snapshot((10, 1)))
        self.assertIsNone(result)
        self.assertEqual(self.node._inputs.counts["raw_lookup_miss"], 1)
        self.assertEqual(
            self.node._last_raw_lookup["raw_lookup_status"], "miss")
        self.assertEqual(
            self.node._last_raw_lookup["raw_lookup_key"], [10, 1])

    def _snapshot(self, key):
        return self.node._inputs.snapshot(key, SimpleNamespace(instance_id="b", generation=1),
                                          _cloud(*key), 1, 1, "fixture")

    def test_late_depth_releases_parked_pair_without_changing_existing_snapshot(self):
        key = (11, 123)
        depth = np.array([[1000, 1000], [1000, 1000]], dtype=np.uint16)
        # stride 1, fx=fy=1, c=0: deprojection of z=1 m pixels (0,0)/(1,1)
        # -> (0,0,1) and (1,1,1).

        def decode(_msg):
            return depth

        def transform(_tf_buffer, pts, source, target, stamp_time,
                      wall_timeout_sec=0.5, poll_sec=0.02, **_kw):
            self.assertEqual((source, target), ("camera", "world"))
            return pts + 1.0, None

        before = self._snapshot(key)
        pair = (before.yolo, before.cloud)
        self.assertIsNone(self.node._inputs.park(key, pair))
        self.node._inputs.add_image(key, _cloud(*key))
        self.assertIsNone(self.node._support_points(before))
        self.assertEqual(self.node._inputs.ready(), pair)
        with mock.patch.object(self.mod.adapters, "depth_array_from_msg", side_effect=decode):
            with mock.patch.object(self.measurement, "_transform_points_to_world", side_effect=transform):
                result = self.node._support_points(self._snapshot(key))

        expected = np.array(
            [[0.0, 0.0, 1.0], [1.0, 0.0, 1.0],
             [0.0, 1.0, 1.0], [1.0, 1.0, 1.0]],
            dtype=np.float32) + 1.0
        self.assertTrue(np.allclose(result, expected))
        self.assertEqual(self.node._inputs.counts["raw_lookup_hit"], 1)
        self.assertEqual(
            self.node._last_raw_lookup["raw_lookup_attempts"], 1)
        self.assertEqual(
            self.node._last_raw_lookup["raw_lookup_status"], "hit")

    def test_raw_lookup_records_tf_failure(self):
        key = (12, 0)
        self.node._inputs.add_image(key, _cloud(*key))
        with mock.patch.object(
                self.mod.adapters, "depth_array_from_msg",
                return_value=np.array(
                    [[1000, 1000], [1000, 1000]], dtype=np.uint16)):
            with mock.patch.object(self.measurement, "_transform_points_to_world",
                                   return_value=(None, "missing tf")):
                result = self.node._support_points(self._snapshot(key))
        self.assertIsNone(result)
        self.assertEqual(self.node._inputs.counts["raw_lookup_tf_fail"], 1)
        self.assertEqual(
            self.node._last_raw_lookup["raw_lookup_status"], "tf_fail")
        self.assertEqual(self.node._last_raw_lookup["tf_error"], "missing tf")
        self.assertEqual(self.node._last_tf_error, "missing tf")
        self.assertIn("DETECT_TF_FAILED: missing tf", self.warnings[0])


class TestUnsettledGeometryRejectsDetect(unittest.TestCase):

    def setUp(self):
        self.mod = _load_detector_module()
        self.node = object.__new__(self.mod.LuggageDetector)
        self.node._cloud_max_age = 8.0
        self.node._use_semantic = True
        self.node._box_epoch_seen = False
        self.node._support_gate_by_key = OrderedDict()
        self.node._last_failure_reason = ""
        self.node._last_cloud_stamp_sec = None
        self.node._last_tf_error = ""

    def _frame(self, sec=10, nanosec=0):
        box = SimpleNamespace()
        return SimpleNamespace(
            header=SimpleNamespace(
                stamp=_stamp(sec, nanosec), frame_id="world"),
            pca_valid=True,
            pca_reason="ok",
            pca_confidence=0.9,
            generation=1,
            box=box,
        )

    def _pin_clock(self, frame):
        now = self.mod.rclpy.time.Time.from_msg(frame.header.stamp)
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: now)

    def test_unsettled_gate_fails_detect_frame(self):
        frame = self._frame()
        self._pin_clock(frame)
        self.node._remember_support_gate(
            frame.header.stamp, "geometry_not_settled")

        detected, confidence = self.node._frame_to_detect(frame)

        self.assertIsNone(detected)
        self.assertEqual(confidence, 0.9)
        self.assertEqual(self.node._last_failure_reason, "geometry_not_settled")
        self.assertFalse(self.mod.should_retry_estimate(
            self.node._last_failure_reason))

    def test_settled_gate_returns_the_box(self):
        frame = self._frame()
        self._pin_clock(frame)
        self.node._remember_support_gate(frame.header.stamp, "")

        detected, confidence = self.node._frame_to_detect(frame)

        self.assertIs(detected, frame.box)
        self.assertEqual(confidence, 0.9)
        self.assertEqual(self.node._last_failure_reason, "ok")

    def test_tf_warning_keeps_reason_code_and_appends_tf2_text(self):
        self.node._note_tf_failure("Lookup would require extrapolation")
        text = self.node._format_stream_warning("DETECT_TF_FAILED", 12)
        self.assertTrue(text.startswith(
            "luggage_detector: stream DETECT_TF_FAILED (n=12): "))
        self.assertIn("extrapolation", text)


def _job(yolo, cloud):
    stamp = cloud.header.stamp
    return SimpleNamespace(key=(stamp.sec, stamp.nanosec), yolo=yolo, cloud=cloud)


class TestLatestEstimateQueue(unittest.TestCase):

    def setUp(self):
        self.mod = _load_detector_module()

    def test_newer_replaces_waiting_pair(self):
        queue = self.mod.LatestEstimateQueue()
        queue.submit(_job("y1", _cloud(1, 0)))
        queue.submit(_job("y2", _cloud(2, 0)))
        inputs = queue.take()
        self.assertEqual(inputs.yolo, "y2")
        self.assertEqual(inputs.cloud.header.stamp.sec, 2)
        self.assertEqual(queue.coalesced, 1)

    def test_older_does_not_replace_newer(self):
        queue = self.mod.LatestEstimateQueue()
        queue.submit(_job("y2", _cloud(2, 0)))
        queue.submit(_job("y1", _cloud(1, 0)))
        inputs = queue.take()
        self.assertEqual(inputs.yolo, "y2")
        self.assertEqual(inputs.cloud.header.stamp.sec, 2)
        self.assertEqual(queue.coalesced, 1)

    def test_bounded_trace_preserves_latest_only_behavior(self):
        queue = self.mod.LatestEstimateQueue(trace_enabled=True)
        for stamp in range(300):
            queue.submit(_job(str(stamp), _cloud(stamp, 0)))
        queue.submit(_job("old", _cloud(1, 0)))
        self.assertEqual(queue.take().yolo, "299")
        trace = queue.trace_snapshot()
        self.assertEqual(len(trace), 256)
        self.assertEqual([r["event"] for r in trace[-2:]], ["discard_older", "take"])
        self.assertTrue(any(r["replaced_stamp_key"] is not None for r in trace))
        trace[0]["event"] = "mutated"
        self.assertNotEqual(queue.trace_snapshot()[0]["event"], "mutated")

    def test_live_policy_keeps_measure_then_releases_on_expiry_and_epoch_change(self):
        import numpy as np
        from types import SimpleNamespace
        now = [1_200_000_000]
        node = SimpleNamespace(_cloud_max_age=1., _box_generation=2, _box_id="box",
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0])))
        measured = SimpleNamespace(generation=2, instance_id="box",
            detections=[SimpleNamespace(label=2, held=False, prompt="box")])
        held = SimpleNamespace(generation=2, instance_id="box", detections=[])
        # Use the real generated stamp type without depending on node aliases.
        from builtin_interfaces.msg import Time
        def cloud(nsec, source):
            return self.mod.adapters.cloud_msg_from_points(np.array([[1.,2.,3.]]),
                Time(sec=1,nanosec=nsec), "world", source=source)
        queue = self.mod.LatestEstimateQueue(trace_enabled=True,
            retain_pending=lambda old,new:self.mod.LuggageDetector._retain_measured_estimate(node,old,new))
        queue.submit(_job(measured,cloud(0,"measure")))
        queue.submit(_job(held,cloud(100_000_000,"hold_track")))
        self.assertIs(queue.take().yolo,measured)
        self.assertEqual(queue.trace_snapshot()[-2]["event"],"retain_measure")
        queue.submit(_job(measured,cloud(0,"measure")))
        now[0]=2_100_000_000
        queue.submit(_job(held,cloud(100_000_000,"hold_track")))
        self.assertIs(queue.take().yolo,held)
        now[0]=1_200_000_000
        queue.submit(_job(measured,cloud(0,"measure")))
        node._box_generation=3
        queue.submit(_job(held,cloud(100_000_000,"hold_track")))
        self.assertIs(queue.take().yolo,held)

    def test_close_unblocks_take(self):
        queue = self.mod.LatestEstimateQueue()
        holder = []

        def run():
            holder.append(queue.take())

        worker = threading.Thread(target=run)
        worker.start()
        worker.join(timeout=0.05)
        self.assertTrue(worker.is_alive())
        queue.close()
        worker.join(timeout=1.0)
        self.assertFalse(worker.is_alive())
        self.assertIsNone(holder[0])


if __name__ == "__main__":
    unittest.main()
