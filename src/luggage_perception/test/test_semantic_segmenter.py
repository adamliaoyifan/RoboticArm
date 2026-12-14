#!/usr/bin/env python3
"""Unit tests for semantic_segmenter (no roscore, no ML deps required)."""

import os
import sys
import unittest

import numpy as np

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

from luggage_perception.semantic_segmenter import (  # noqa: E402
    LABEL_BACKGROUND,
    LABEL_CARGO,
    LABEL_CONTAINER_WALL,
    LABEL_ROBOT_ARM,
    LABEL_UNKNOWN,
    StubSegmenter,
    apply_self_body_mask,
    apply_wrist_self_body,
    assign_temporal_hold_instance,
    backend_matches_require,
    bbox_mask_overlap,
    build_segmenter,
    colorize_label_map,
    compact_detections,
    detections_dropped_by_self_body,
)


class TestClassMapping(unittest.TestCase):
    def test_known_prompts_resolve(self):
        from luggage_perception.semantic_segmenter import _resolve_class_mapping
        prompts = ["suitcase", "container", "floor"]
        mapping = _resolve_class_mapping(prompts, {
            "suitcase": 2, "container": 1, "floor": 0,
        })
        self.assertEqual(mapping["suitcase"], LABEL_CARGO)
        self.assertEqual(mapping["container"], LABEL_CONTAINER_WALL)
        self.assertEqual(mapping["floor"], LABEL_BACKGROUND)

    def test_unknown_prompt_defaults_to_unknown(self):
        from luggage_perception.semantic_segmenter import _resolve_class_mapping
        mapping = _resolve_class_mapping(["weird thing"], {})
        self.assertEqual(mapping["weird thing"], LABEL_UNKNOWN)

    def test_label_name_resolves_when_no_explicit_mapping(self):
        from luggage_perception.semantic_segmenter import _resolve_class_mapping
        mapping = _resolve_class_mapping(["cargo"], {})
        self.assertEqual(mapping["cargo"], LABEL_CARGO)


class TestStubSegmenter(unittest.TestCase):
    def test_stub_returns_all_background(self):
        seg = StubSegmenter(["suitcase", "box"], {"suitcase": 2, "box": 2})
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        label_map, detections = seg.segment(img)
        self.assertEqual(label_map.shape, (480, 640))
        self.assertEqual(label_map.dtype, np.uint8)
        self.assertTrue((label_map == LABEL_BACKGROUND).all())
        self.assertEqual(detections, [])
        stats = seg.last_stats
        self.assertEqual(stats["backend"], "stub")
        self.assertEqual(stats["detection_count"], 0)
        self.assertEqual(stats["label_counts"][LABEL_BACKGROUND], 480 * 640)


class TestBuildSegmenter(unittest.TestCase):
    def test_build_stub(self):
        seg = build_segmenter({
            "backend": "stub",
            "prompts": ["suitcase"],
            "class_mapping": {"suitcase": 2},
        })
        self.assertEqual(seg.last_stats["backend"], "stub")
        self.assertEqual(seg.prompts, ["suitcase"])
        self.assertEqual(seg.class_mapping["suitcase"], LABEL_CARGO)
        self.assertIsNotNone(seg.temporal_gate)

    def test_temporal_window_one_disables_gate(self):
        seg = build_segmenter({
            "backend": "stub",
            "prompts": ["suitcase"],
            "temporal_window_frames": 1,
        })
        self.assertIsNone(seg.temporal_gate)

    def test_build_unknown_backend_raises(self):
        with self.assertRaises(ValueError):
            build_segmenter({"backend": "nonsense", "prompts": []})

    def test_require_backend_aliases_bbox_fill_and_yolo_world(self):
        live = "bbox_fill:/share/luggage_perception/models/yolov8s-world.pt"
        self.assertTrue(backend_matches_require(live, "yolo_world"))
        self.assertTrue(backend_matches_require(live, "bbox_fill"))
        self.assertTrue(backend_matches_require(live, ""))
        self.assertFalse(backend_matches_require(live, "yolo_world_sam2"))
        self.assertFalse(
            backend_matches_require("stub(fallback:yolo_world:ultralytics)",
                                    "yolo_world"))
        self.assertFalse(
            backend_matches_require("yolo_world_sam2:weights", "yolo_world"))

    def test_build_yolo_world_falls_back_when_deps_missing(self):
        # Simulate ultralytics being unavailable so the bbox_fill backend
        # cannot construct — build_segmenter must degrade to stub, not raise
        # and not attempt a model download.
        import importlib
        real_ultralytics = sys.modules.pop("ultralytics", None)
        sys.modules["ultralytics"] = None  # forces ImportError on `import`

        try:
            seg = build_segmenter({
                "backend": "yolo_world",
                "prompts": ["suitcase"],
                "class_mapping": {"suitcase": 2},
                "model_name": "yolov8s-world.pt",
                "device": "cpu",
            })
        finally:
            if real_ultralytics is not None:
                sys.modules["ultralytics"] = real_ultralytics
            else:
                del sys.modules["ultralytics"]
            # Drop any cached submodule references left over.
            for key in list(sys.modules.keys()):
                if key.startswith("ultralytics."):
                    sys.modules.pop(key, None)

        self.assertIn("stub", seg.last_stats["backend"])
        self.assertIn("yolo_world", seg.last_stats["backend"])


class TestColorize(unittest.TestCase):
    def test_colorize_shape(self):
        label_map = np.zeros((10, 12), dtype=np.uint8)
        label_map[2:4, 3:7] = LABEL_CARGO
        bgr = colorize_label_map(label_map)
        self.assertEqual(bgr.shape, (10, 12, 3))
        self.assertEqual(bgr.dtype, np.uint8)
        # Cargo palette is (0, 0, 220) in BGR.
        self.assertTrue((bgr[3, 5] == [0, 0, 220]).all())


class TestCompactDetections(unittest.TestCase):
    def test_drops_mask_and_is_json_safe(self):
        import json
        dets = compact_detections([{
            "label": LABEL_CARGO,
            "prompt": "box",
            "confidence": 0.4,
            "bbox": [1.2, 2.8, 9.1, 10.6],
            "held": False,
            "mask": np.ones((4, 4), dtype=bool),
        }])
        self.assertNotIn("mask", dets[0])
        self.assertEqual(dets[0]["bbox"], [1, 3, 9, 11])
        json.dumps(dets)

    def test_keeps_instance_id(self):
        dets = compact_detections([{
            "label": LABEL_CARGO,
            "prompt": "box",
            "confidence": 0.4,
            "bbox": [1, 2, 9, 10],
            "instance_id": 3,
        }])
        self.assertEqual(dets[0]["instance_id"], 3)


class TestDrawOverlay(unittest.TestCase):
    def test_overlay_draws_bbox_and_mask(self):
        try:
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("cv2 not available in test environment")
        from luggage_perception.semantic_segmenter import draw_detections_overlay

        rgb = np.full((60, 80, 3), 200, dtype=np.uint8)  # grey background
        mask = np.zeros((60, 80), dtype=bool)
        mask[15:45, 45:65] = True
        detections = [
            {
                "label": LABEL_CARGO,
                "prompt": "suitcase",
                "confidence": 0.87,
                "bbox": [10, 10, 30, 40],
            },
            {
                "label": LABEL_UNKNOWN,
                "prompt": "box",
                "confidence": 0.55,
                "bbox": [40, 5, 70, 50],
                "mask": mask,
            },
        ]

        bgr = draw_detections_overlay(rgb, detections)
        self.assertEqual(bgr.shape, (60, 80, 3))
        self.assertEqual(bgr.dtype, np.uint8)
        # Cargo bbox top-left corner is drawn in cargo red (0, 0, 220).
        self.assertTrue((bgr[10, 10] == [0, 0, 220]).all())

        # Empty-detections path returns the plain BGR-converted image.
        plain = draw_detections_overlay(rgb, [])
        self.assertTrue((plain == cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)).all())


if __name__ == "__main__":
    unittest.main()


class TestUpdateCopyOutput(unittest.TestCase):
    """update()/copy_output() snapshot contract (Todo 1)."""

    def test_copy_output_none_before_update(self):
        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"]})
        self.assertIsNone(seg.copy_output())

    def test_update_copies_stamp_and_frame(self):
        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"],
                               "temporal_window_frames": 0})
        rgb = np.zeros((12, 16, 3), dtype=np.uint8)
        seg.update(rgb, stamp=123.5, frame_id="camera_depth_optical_frame")
        out = seg.copy_output()
        self.assertIsNotNone(out)
        self.assertEqual(out.stamp, 123.5)
        self.assertEqual(out.frame_id, "camera_depth_optical_frame")
        self.assertEqual(out.label_map.shape, (12, 16))
        self.assertEqual(out.label_map.dtype, np.uint8)
        self.assertIsNone(out.instance_map)
        self.assertEqual(out.generation, 0)
        self.assertEqual(out.instance_id, "")
        self.assertEqual(out.stats.get("generation"), 0)
        self.assertIn("backend", out.stats)

    def test_temporal_stub_copies_exact_stamp_and_empty_instance_map(self):
        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"]})
        rgb = np.zeros((12, 16, 3), dtype=np.uint8)
        for ns in (123456789, 123456790):
            key = (1797038500, ns)
            seg.update(rgb, key[0] + ns / 1e9, "optical", stamp_key=key)
            out = seg.copy_output()
            self.assertEqual(out.stamp_key, key)
            np.testing.assert_array_equal(
                out.instance_map, np.zeros((12, 16), np.uint16))

    def test_second_update_does_not_mutate_first_output(self):
        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"]})
        rgb = np.zeros((12, 16, 3), dtype=np.uint8)
        seg.update(rgb, stamp=1.0, frame_id="f1")
        first = seg.copy_output()
        seg.update(rgb, stamp=2.0, frame_id="f2")
        self.assertEqual(first.stamp, 1.0)
        self.assertEqual(first.frame_id, "f1")
        self.assertEqual(seg.copy_output().stamp, 2.0)

    def test_mutating_returned_output_does_not_leak(self):
        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"]})
        rgb = np.zeros((12, 16, 3), dtype=np.uint8)
        seg.update(rgb, stamp=1.0, frame_id="f")
        out = seg.copy_output()
        out.label_map[:] = 9
        out.stats["backend"] = "tampered"
        fresh = seg.copy_output()
        self.assertEqual(int(fresh.label_map.max()), 0)
        self.assertNotEqual(fresh.stats["backend"], "tampered")

    def test_update_copies_task_epoch_onto_output(self):
        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"]})
        rgb = np.zeros((12, 16, 3), dtype=np.uint8)
        seg.update(
            rgb, stamp=5.0, frame_id="optical",
            generation=2, instance_id="pickup_box_0001_carryon")
        out = seg.copy_output()
        self.assertEqual(out.generation, 2)
        self.assertEqual(out.instance_id, "pickup_box_0001_carryon")
        self.assertEqual(out.stats["generation"], 2)
        self.assertEqual(out.stats["instance_id"], "pickup_box_0001_carryon")
        first = out
        seg.update(rgb, stamp=6.0, frame_id="optical", generation=3,
                   instance_id="pickup_box_0002_carryon")
        self.assertEqual(first.generation, 2)
        self.assertEqual(first.instance_id, "pickup_box_0001_carryon")

    def test_detection_mask_is_copied(self):
        # A backend that returns detections with an HxW bool mask (SAM2 shape).
        mask = np.zeros((12, 16), dtype=bool)
        mask[2:6, 3:9] = True
        detections = [{"label": 2, "prompt": "suitcase", "confidence": 0.9,
                       "bbox": [3, 2, 9, 6], "mask": mask}]

        from luggage_perception.semantic_segmenter import SemanticSegmenter

        class _Det(SemanticSegmenter):
            def segment(self, rgb_image):
                label_map = np.zeros(rgb_image.shape[:2], dtype=np.uint8)
                label_map[mask] = 2
                self._instance_map = np.where(mask, 1, 0).astype(np.uint16)
                return label_map, detections

        seg = _Det(["suitcase"])
        rgb = np.zeros((12, 16, 3), dtype=np.uint8)
        seg.update(rgb, stamp=1.0, frame_id="f")
        out = seg.copy_output()
        self.assertEqual(len(out.detections), 1)
        self.assertIsNotNone(out.instance_map)
        # Mutate the ORIGINAL arrays the backend still references.
        mask[:] = False
        seg._instance_map[:] = 0
        self.assertTrue(out.detections[0]["mask"].any())
        # The snapshot kept the original instance ids.
        self.assertGreater(int(out.instance_map.sum()), 0)

    def test_stub_fallback_backend_name(self):
        # Direct construction with a missing ML dep path is covered by
        # build_segmenter's fallback; assert the naming contract here.
        seg = build_segmenter({"backend": "stub", "prompts": ["x"]})
        self.assertTrue(seg.last_stats["backend"].startswith("stub"))


class TestWristSelfBody(unittest.TestCase):
    def test_disabled_frac_is_noop(self):
        labels = np.zeros((10, 8), dtype=np.uint8)
        labels[8:, :] = LABEL_CARGO
        dets = [{"label": LABEL_CARGO, "prompt": "x", "confidence": 0.2,
                 "bbox": [0, 8, 8, 10]}]
        out, kept, inst, n_self = apply_wrist_self_body(labels, dets, 0.0)
        self.assertEqual(n_self, 0)
        self.assertEqual(int((out == LABEL_CARGO).sum()), 16)
        self.assertEqual(len(kept), 1)
        self.assertIsNone(inst)

    def test_band_relabels_and_drops_bottom_box(self):
        labels = np.zeros((100, 10), dtype=np.uint8)
        labels[20:50, :] = LABEL_CARGO
        labels[85:, :] = LABEL_CARGO
        dets = [
            {"label": LABEL_CARGO, "prompt": "box", "confidence": 0.18,
             "bbox": [0, 20, 10, 50]},
            {"label": LABEL_CARGO, "prompt": "panel", "confidence": 0.22,
             "bbox": [0, 85, 10, 100]},
        ]
        inst = np.zeros((100, 10), dtype=np.uint16)
        inst[85:, :] = 7
        out, kept, inst_out, n_self = apply_wrist_self_body(
            labels, dets, 0.85, instance_map=inst)
        self.assertEqual(n_self, 15 * 10)
        self.assertTrue(np.all(out[85:] == LABEL_ROBOT_ARM))
        self.assertTrue(np.all(out[20:50] == LABEL_CARGO))
        self.assertEqual(len(kept), 1)
        self.assertEqual(kept[0]["bbox"], [0, 20, 10, 50])
        self.assertTrue(np.all(inst_out[85:] == 0))
        self.assertEqual(int(labels[85, 0]), LABEL_CARGO)

    def test_straddling_bbox_dropped_when_half_on_band(self):
        labels = np.zeros((10, 4), dtype=np.uint8)
        dets = [{"label": LABEL_CARGO, "prompt": "x", "confidence": 0.1,
                 "bbox": [0, 6, 4, 10]}]
        out, kept, _, _ = apply_wrist_self_body(labels, dets, 0.8)
        self.assertEqual(kept, [])
        self.assertTrue(np.all(out[8:] == LABEL_ROBOT_ARM))

    def test_mesh_mask_paints_arc_not_full_width(self):
        labels = np.zeros((20, 20), dtype=np.uint8)
        labels[:, :] = LABEL_CARGO
        body = np.zeros((20, 20), dtype=bool)
        body[16:, 6:14] = True
        dets = [
            {"label": LABEL_CARGO, "prompt": "box", "confidence": 0.2,
             "bbox": [0, 0, 20, 12]},
            {"label": LABEL_CARGO, "prompt": "panel", "confidence": 0.3,
             "bbox": [6, 16, 14, 20]},
        ]
        out, kept, _, n_self = apply_self_body_mask(labels, dets, body)
        self.assertEqual(n_self, 4 * 8)
        self.assertTrue(np.all(out[16:, 6:14] == LABEL_ROBOT_ARM))
        self.assertTrue(np.all(out[:16] == LABEL_CARGO))
        self.assertEqual(len(kept), 1)
        self.assertEqual(kept[0]["prompt"], "box")

    def test_bbox_overlap_and_dropped_list(self):
        body = np.zeros((20, 20), dtype=bool)
        body[16:, :] = True
        before = [
            {"label": LABEL_CARGO, "prompt": "box", "confidence": 0.4,
             "bbox": [0, 0, 10, 10]},
            {"label": LABEL_CARGO, "prompt": "panel", "confidence": 0.3,
             "bbox": [0, 16, 20, 20]},
        ]
        after = [before[0]]
        dropped = detections_dropped_by_self_body(before, after, body)
        self.assertEqual(len(dropped), 1)
        self.assertEqual(dropped[0]["prompt"], "panel")
        self.assertGreaterEqual(dropped[0]["self_body_overlap"], 0.99)
        self.assertAlmostEqual(bbox_mask_overlap([0, 0, 10, 10], body), 0.0)

    def test_update_applies_config_frac(self):
        seg = build_segmenter({
            "backend": "stub",
            "prompts": ["x"],
            "self_body_row_start_frac": 0.85,
        })
        rgb = np.zeros((100, 10, 3), dtype=np.uint8)
        seg.update(rgb, stamp=1.0, frame_id="f")
        out = seg.copy_output()
        self.assertTrue(np.all(out.label_map[85:] == LABEL_ROBOT_ARM))
        self.assertTrue(np.all(out.label_map[:85] == LABEL_BACKGROUND))
        self.assertEqual(out.stats["self_body_pixels"], 15 * 10)
        self.assertEqual(out.stats["label_counts"][LABEL_ROBOT_ARM], 150)


class TestCombinedSelfBody(unittest.TestCase):
    """Panel flanks outside the mesh silhouette must still be dropped."""

    def test_union_covers_flanks_the_mesh_misses(self):
        from luggage_perception.semantic_segmenter import (
            combined_self_body_mask)
        mesh = np.zeros((480, 640), dtype=bool)
        mesh[424:, 202:481] = True          # measured silhouette extent
        body = combined_self_body_mask(mesh, 0.85, (480, 640))
        self.assertTrue(body[440, 100])     # left flank, mesh missed it
        self.assertTrue(body[440, 600])     # right flank
        self.assertTrue(body[430, 300])     # still covers the mesh itself
        self.assertFalse(body[392, 300])    # suitcase rows stay free

    def test_no_mesh_falls_back_to_band(self):
        from luggage_perception.semantic_segmenter import (
            combined_self_body_mask)
        body = combined_self_body_mask(None, 0.85, (480, 640))
        self.assertTrue(body[408:].all())
        self.assertFalse(body[:408].any())

    def test_disabled_when_no_mesh_and_no_band(self):
        from luggage_perception.semantic_segmenter import (
            combined_self_body_mask)
        self.assertFalse(combined_self_body_mask(None, 0.0, (48, 64)).any())

    def test_update_drops_flank_cargo_and_reports_miss(self):
        from luggage_perception.semantic_segmenter import SemanticSegmenter
        from luggage_perception.detection_temporal_gate import (
            DetectionTemporalGate)

        class _PanelOnly(SemanticSegmenter):
            """Reproduces trial_03: only the panel flanks score cargo."""

            def segment(self, rgb_image):
                labels = np.zeros(rgb_image.shape[:2], dtype=np.uint8)
                labels[431:480, 17:256] = LABEL_CARGO
                labels[431:480, 431:570] = LABEL_CARGO
                return labels, [
                    {"label": LABEL_CARGO, "prompt": "platform",
                     "confidence": 0.17, "bbox": [17, 431, 256, 480]},
                    {"label": LABEL_CARGO, "prompt": "platform",
                     "confidence": 0.17, "bbox": [431, 431, 570, 480]},
                ]

        seg = _PanelOnly(["platform"], {"platform": LABEL_CARGO})
        seg.self_body_row_start_frac = 0.85
        mesh = np.zeros((480, 640), dtype=bool)
        mesh[424:, 202:481] = True
        seg.self_body_mask = mesh
        seg.temporal_gate = DetectionTemporalGate(window_size=5)

        seg.update(np.full((480, 640, 3), 40, dtype=np.uint8), 1.0, "f")
        out = seg.copy_output()
        self.assertEqual(int((out.label_map == LABEL_CARGO).sum()), 0)
        self.assertEqual(out.detections, ())
        # The vote must now see a genuine miss, not a phantom cargo frame.
        self.assertFalse(out.stats["temporal"]["raw_cargo"])
        self.assertFalse(out.stats["temporal"]["held"])
        self.assertFalse(out.stats["raw_cargo"])
        self.assertEqual(out.stats["n_yolo_cargo_before_self_body"], 2)
        self.assertEqual(out.stats["n_dropped_self_body"], 2)
        dropped = out.stats["detections_dropped_self_body"]
        self.assertEqual(len(dropped), 2)
        for item in dropped:
            self.assertEqual(item["dropped"], "self_body")
            self.assertGreaterEqual(item["self_body_overlap"], 0.5)
            self.assertIn("bbox", item)
        self.assertFalse(out.stats["held"])

    def test_update_premasks_self_body_before_segment(self):
        """A backend that only fires on bright panel pixels must see grey."""
        from luggage_perception.semantic_segmenter import SemanticSegmenter

        class _BrightPanel(SemanticSegmenter):
            def segment(self, rgb_image):
                labels = np.zeros(rgb_image.shape[:2], dtype=np.uint8)
                dets = []
                bottom = rgb_image[85:, :, 0]
                if bottom.size and float(bottom.mean()) > 200.0:
                    labels[85:] = LABEL_CARGO
                    dets.append({
                        "label": LABEL_CARGO, "prompt": "panel",
                        "confidence": 0.9, "bbox": [0, 85, 10, 100],
                    })
                labels[10:40, :] = LABEL_CARGO
                dets.insert(0, {
                    "label": LABEL_CARGO, "prompt": "box",
                    "confidence": 0.9, "bbox": [0, 10, 10, 40],
                })
                return labels, dets

        seg = _BrightPanel(["box"], {"box": LABEL_CARGO})
        seg.self_body_row_start_frac = 0.85
        rgb = np.full((100, 10, 3), 255, dtype=np.uint8)
        seg.update(rgb, stamp=1.0, frame_id="f")
        out = seg.copy_output()
        prompts = [d["prompt"] for d in out.detections]
        self.assertIn("box", prompts)
        self.assertNotIn("panel", prompts)
        self.assertTrue(np.all(out.label_map[85:] != LABEL_CARGO))

    def test_update_clears_unaccepted_cargo_bbox_from_mask(self):
        import json
        from luggage_perception.semantic_segmenter import (
            SemanticSegmenter, WorkspaceAcceptanceContext)

        fixture_path = os.path.join(
            os.path.dirname(__file__), "fixtures", "pf_r8",
            "acceptance_fixture.json")
        with open(fixture_path, encoding="utf-8") as handle:
            fixture = json.load(handle)
        cam, ws = fixture["camera"], fixture["workspace"]
        ctx = WorkspaceAcceptanceContext(
            fx=float(cam["fx"]), fy=float(cam["fy"]),
            cx=float(cam["cx"]), cy=float(cam["cy"]),
            plane_z=float(ws["plane_z"]),
            center_xy=tuple(float(v) for v in ws["center_xy"]),
            half_xy=tuple(float(v) for v in ws["half_xy"]),
            margin=float(ws["margin"]),
            optical_to_world=tuple(
                tuple(float(v) for v in row)
                for row in cam["optical_to_world"]),
        )
        suitcase = [178, 144, 405, 297]
        pedestal = [611, 112, 640, 295]

        class _Both(SemanticSegmenter):
            def segment(self, rgb_image):
                labels = np.zeros(rgb_image.shape[:2], dtype=np.uint8)
                x1, y1, x2, y2 = suitcase
                labels[y1:y2, x1:x2] = LABEL_CARGO
                x1, y1, x2, y2 = pedestal
                labels[y1:y2, x1:x2] = LABEL_CARGO
                return labels, [
                    {"label": LABEL_CARGO, "prompt": "suitcase",
                     "confidence": 0.4, "bbox": suitcase},
                    {"label": LABEL_CARGO, "prompt": "pedestal",
                     "confidence": 0.2, "bbox": pedestal},
                ]

        seg = _Both(["suitcase"], {"suitcase": LABEL_CARGO})
        seg.workspace_ctx = ctx
        rgb = np.full((480, 640, 3), 40, dtype=np.uint8)
        seg.update(rgb, stamp=1.0, frame_id="f")
        out = seg.copy_output()
        sx1, sy1, sx2, sy2 = suitcase
        px1, py1, px2, py2 = pedestal
        self.assertTrue(np.all(out.label_map[sy1:sy2, sx1:sx2] == LABEL_CARGO))
        self.assertTrue(np.all(out.label_map[py1:py2, px1:px2] == LABEL_BACKGROUND))
        self.assertGreater(int(out.stats["unaccepted_cargo_pixels_cleared"]), 0)
        accepted = [d["accepted"] for d in out.detections]
        self.assertEqual(accepted, [True, False])


class TestRestrictCargoMask(unittest.TestCase):
    def test_missing_accepted_key_leaves_mask(self):
        from luggage_perception.semantic_segmenter import (
            restrict_cargo_mask_to_accepted)
        labels = np.zeros((10, 10), dtype=np.uint8)
        labels[2:8, 2:8] = LABEL_CARGO
        out, _, n = restrict_cargo_mask_to_accepted(
            labels, [{"label": LABEL_CARGO, "bbox": [2, 2, 8, 8]}])
        self.assertEqual(n, 0)
        self.assertTrue(np.array_equal(out, labels))

    def test_unaccepted_bbox_is_cleared(self):
        from luggage_perception.semantic_segmenter import (
            restrict_cargo_mask_to_accepted)
        labels = np.zeros((10, 12), dtype=np.uint8)
        labels[1:4, 1:4] = LABEL_CARGO
        labels[1:4, 8:11] = LABEL_CARGO
        labels[6:9, 1:4] = LABEL_ROBOT_ARM
        dets = [
            {"label": LABEL_CARGO, "accepted": True, "bbox": [1, 1, 4, 4]},
            {"label": LABEL_CARGO, "accepted": False, "bbox": [8, 1, 11, 4]},
        ]
        out, _, n = restrict_cargo_mask_to_accepted(labels, dets)
        self.assertEqual(n, 9)
        self.assertTrue(np.all(out[1:4, 1:4] == LABEL_CARGO))
        self.assertTrue(np.all(out[1:4, 8:11] == LABEL_BACKGROUND))
        self.assertTrue(np.all(out[6:9, 1:4] == LABEL_ROBOT_ARM))


class TestUnacceptBorderCargo(unittest.TestCase):
    def test_unaccepts_border_when_inner_exists(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        inner = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.5,
                 "bbox": [40, 40, 80, 90]}
        border = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.4,
                  "bbox": [600, 20, 640, 200]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [inner, border], (480, 640), margin=12)
        self.assertEqual(n, 1)
        self.assertTrue(inner["accepted"])
        self.assertFalse(border["accepted"])
        self.assertEqual(border["accept_reason"], "border_cargo_with_inner")

    def test_rejects_strip_when_it_is_the_only_box(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        border = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.5,
                  "bbox": [600, 20, 640, 200]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [border], (480, 640), margin=12)
        self.assertEqual(n, 1)
        self.assertFalse(border["accepted"])
        self.assertEqual(border["accept_reason"], "edge_strip_rejected")

    def test_keeps_clipped_suitcase_when_small_inner_exists(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        inner = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.35,
                 "bbox": [200, 80, 260, 140]}
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.6,
                     "bbox": [0, 60, 200, 260]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [inner, suitcase], (480, 640), margin=12)
        self.assertEqual(n, 1)
        self.assertFalse(inner["accepted"])
        self.assertTrue(suitcase["accepted"])

    def test_max_confidence_beats_larger_area(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        huge = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.015,
                "bbox": [6, 0, 638, 330]}
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.589,
                    "bbox": [119, 27, 512, 365]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [huge, suitcase], (480, 640))
        self.assertEqual(n, 1)
        self.assertTrue(suitcase["accepted"])
        self.assertFalse(huge["accepted"])
        self.assertEqual(huge["accept_reason"], "cargo_below_min_conf")

    def test_scene_phrase_box_loses_to_the_suitcase_inside_it(self):
        # 2026-12-05 standard box: the "luggage on a platform" box scored
        # above the suitcase box and its filled mask refused the detection.
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        scene = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.365,
                 "bbox": [192, 3, 640, 302]}
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.323,
                    "bbox": [201, 69, 509, 268]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [scene, suitcase], (360, 640))
        self.assertEqual(n, 1)
        self.assertTrue(suitcase["accepted"])
        self.assertFalse(scene["accepted"])
        self.assertEqual(scene["accept_reason"], "outer_cargo_with_inner")

    def test_three_nested_boxes_keep_the_suitcase_not_the_middle_one(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        scene = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.352,
                 "bbox": [191, 2, 640, 301]}
        middle = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.233,
                  "bbox": [196, 1, 512, 294]}
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.267,
                    "bbox": [199, 67, 509, 267]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [scene, middle, suitcase], (360, 640))
        self.assertEqual(n, 2)
        self.assertTrue(suitcase["accepted"])
        self.assertEqual(scene["accept_reason"], "outer_cargo_with_inner")
        self.assertEqual(middle["accept_reason"], "border_cargo_with_inner")

    def test_part_of_a_suitcase_is_not_an_inner_box(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.30,
                    "bbox": [192, 24, 638, 305]}
        part = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.32,
                "bbox": [300, 120, 360, 180]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [suitcase, part], (360, 640))
        self.assertEqual(n, 1)
        self.assertTrue(part["accepted"])
        self.assertEqual(suitcase["accept_reason"], "border_cargo_with_inner")

    def test_adjacent_boxes_keep_the_most_confident_one(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        left = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.6,
                "bbox": [0, 60, 200, 260]}
        right = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.9,
                 "bbox": [220, 70, 420, 270]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [left, right], (360, 640))
        self.assertEqual(n, 1)
        self.assertTrue(right["accepted"])
        self.assertFalse(left["accepted"])

    def test_unaccepts_all_when_nothing_above_floor(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        low = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.015,
               "bbox": [6, 0, 638, 330]}
        dets, n = unaccept_border_cargo_when_inner_exists([low], (480, 640))
        self.assertEqual(n, 1)
        self.assertFalse(low["accepted"])
        self.assertEqual(low["accept_reason"], "cargo_below_min_conf")

    def test_keeps_correct_aabb_at_0p24(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.243,
                    "bbox": [142, 95, 507, 307]}
        huge = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.016,
                "bbox": [0, 0, 597, 338]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [suitcase, huge], (480, 640))
        self.assertEqual(n, 1)
        self.assertTrue(suitcase["accepted"])
        self.assertFalse(huge["accepted"])

    def test_honest_miss_when_in_workspace_is_0p02(self):
        from luggage_perception.semantic_segmenter import (
            unaccept_border_cargo_when_inner_exists)
        suitcase = {"label": LABEL_CARGO, "accepted": True, "confidence": 0.017,
                    "bbox": [106, 85, 434, 324]}
        dets, n = unaccept_border_cargo_when_inner_exists(
            [suitcase], (480, 640))
        self.assertEqual(n, 1)
        self.assertFalse(suitcase["accepted"])


class TestUpdateTemporalHold(unittest.TestCase):
    def test_update_holds_bbox_on_flicker_miss(self):
        from luggage_perception.semantic_segmenter import SemanticSegmenter
        from luggage_perception.detection_temporal_gate import (
            DetectionTemporalGate)

        class _Flicker(SemanticSegmenter):
            def __init__(self):
                super().__init__(["box"], {"box": LABEL_CARGO})
                self.n = 0

            def segment(self, rgb_image):
                self.n += 1
                labels = np.zeros(rgb_image.shape[:2], dtype=np.uint8)
                if self.n <= 3:
                    labels[8:30, 10:40] = LABEL_CARGO
                    return labels, [{
                        "label": LABEL_CARGO, "prompt": "box",
                        "confidence": 0.4, "bbox": [10, 8, 40, 30],
                    }]
                return labels, []

        seg = _Flicker()
        seg.temporal_gate = DetectionTemporalGate(window_size=5)
        rgb = np.full((48, 64, 3), 40, dtype=np.uint8)
        for i in range(3):
            seg.update(rgb, stamp=float(i), frame_id="f")
            self.assertFalse(
                seg.copy_output().stats.get("temporal", {}).get("held"))
        seg.update(rgb, stamp=3.0, frame_id="f")
        out = seg.copy_output()
        self.assertTrue(out.stats["temporal"]["held"])
        self.assertGreater(int((out.label_map == LABEL_CARGO).sum()), 0)
        self.assertTrue(any(d.get("held") for d in out.detections))


class TestLowConfRobotArmFloor(unittest.TestCase):
    """A 0.006 robot-arm AABB must not erase an accepted cargo box."""

    def _backend(self, dets):
        from luggage_perception.semantic_segmenter import SemanticSegmenter

        class _Paint(SemanticSegmenter):
            def segment(self, rgb_image):
                labels = np.zeros(rgb_image.shape[:2], dtype=np.uint8)
                for det in dets:
                    x1, y1, x2, y2 = (int(v) for v in det["bbox"])
                    labels[y1:y2, x1:x2] = int(det["label"])
                return labels, [dict(d) for d in dets]

        seg = _Paint(["box", "robot arm"])
        seg.temporal_gate = None
        return seg

    def test_helper_restores_cargo_under_low_conf_arm(self):
        from luggage_perception.semantic_segmenter import (
            suppress_low_conf_robot_arm)
        labels = np.zeros((20, 20), dtype=np.uint8)
        labels[4:16, 4:16] = LABEL_ROBOT_ARM
        dets = [
            {"label": LABEL_CARGO, "prompt": "box", "confidence": 0.40,
             "bbox": [4, 4, 16, 16]},
            {"label": LABEL_ROBOT_ARM, "prompt": "robot arm",
             "confidence": 0.0058, "bbox": [4, 4, 16, 16]},
        ]
        out, kept, _, n_drop = suppress_low_conf_robot_arm(labels, dets, 0.5)
        self.assertEqual(n_drop, 1)
        self.assertEqual(len(kept), 1)
        self.assertEqual(kept[0]["label"], LABEL_CARGO)
        self.assertTrue(np.all(out[4:16, 4:16] == LABEL_CARGO))

    def test_update_ignores_arm_below_floor(self):
        dets = [
            {"label": LABEL_CARGO, "prompt": "box", "confidence": 0.40,
             "bbox": [4, 4, 16, 16]},
            {"label": LABEL_ROBOT_ARM, "prompt": "robot arm",
             "confidence": 0.0058, "bbox": [4, 5, 16, 16]},
        ]
        seg = self._backend(dets)
        seg.update(np.zeros((20, 20, 3), dtype=np.uint8), 1.0, "f")
        out = seg.copy_output()
        self.assertEqual(out.stats["n_dropped_low_conf_robot_arm"], 1)
        self.assertAlmostEqual(out.stats["robot_arm_confidence_threshold"], 0.5)
        self.assertAlmostEqual(out.stats["confidence_threshold"], 0.2)
        self.assertAlmostEqual(out.stats["cargo_min_confidence"], 0.2)
        self.assertTrue(np.all(out.label_map[4:16, 4:16] == LABEL_CARGO))
        self.assertFalse(any(
            int(d["label"]) == LABEL_ROBOT_ARM for d in out.detections))

    def test_update_keeps_arm_at_or_above_floor(self):
        dets = [
            {"label": LABEL_CARGO, "prompt": "box", "confidence": 0.40,
             "bbox": [4, 4, 16, 16]},
            {"label": LABEL_ROBOT_ARM, "prompt": "robot arm",
             "confidence": 0.51, "bbox": [4, 4, 16, 16]},
        ]
        seg = self._backend(dets)
        seg.update(np.zeros((20, 20, 3), dtype=np.uint8), 1.0, "f")
        out = seg.copy_output()
        self.assertEqual(out.stats["n_dropped_low_conf_robot_arm"], 0)
        self.assertTrue(np.all(out.label_map[4:16, 4:16] == LABEL_ROBOT_ARM))

    def test_zero_floor_keeps_low_conf_arm(self):
        labels = np.zeros((8, 8), dtype=np.uint8)
        labels[:, :] = LABEL_ROBOT_ARM
        dets = [{"label": LABEL_ROBOT_ARM, "prompt": "robot arm",
                 "confidence": 0.006, "bbox": [0, 0, 8, 8]}]
        from luggage_perception.semantic_segmenter import (
            suppress_low_conf_robot_arm)
        out, kept, _, n_drop = suppress_low_conf_robot_arm(labels, dets, 0.0)
        self.assertEqual(n_drop, 0)
        self.assertEqual(len(kept), 1)
        self.assertTrue(np.all(out == LABEL_ROBOT_ARM))


class TestLiveConfidenceParams(unittest.TestCase):
    def test_set_and_reject(self):
        from luggage_perception.semantic_segmenter import (
            StubSegmenter, set_live_confidence_param)

        seg = StubSegmenter(["suitcase"])
        ok, reason = set_live_confidence_param(
            seg, "confidence_threshold", 0.35)
        self.assertTrue(ok, reason)
        self.assertAlmostEqual(seg.confidence_threshold, 0.35)
        ok, reason = set_live_confidence_param(
            seg, "cargo_min_confidence", 0.4)
        self.assertTrue(ok, reason)
        self.assertAlmostEqual(seg.cargo_min_confidence, 0.4)
        ok, reason = set_live_confidence_param(
            seg, "robot_arm_confidence_threshold", 0.6)
        self.assertTrue(ok, reason)
        self.assertAlmostEqual(seg.robot_arm_confidence_threshold, 0.6)
        ok, reason = set_live_confidence_param(
            seg, "confidence_threshold", 1.5)
        self.assertFalse(ok)
        self.assertIn("[0, 1]", reason)
        self.assertAlmostEqual(seg.confidence_threshold, 0.35)
        ok, reason = set_live_confidence_param(seg, "not_a_floor", 0.2)
        self.assertFalse(ok)

    def test_build_segmenter_defaults_match_yaml_floors(self):
        from luggage_perception.semantic_segmenter import build_segmenter

        seg = build_segmenter({"backend": "stub", "prompts": ["suitcase"]})
        self.assertAlmostEqual(seg.confidence_threshold, 0.2)
        self.assertAlmostEqual(seg.cargo_min_confidence, 0.2)
        self.assertAlmostEqual(seg.robot_arm_confidence_threshold, 0.5)



class TestOfflineClipVendor(unittest.TestCase):
    """[ST09-I S5.7-5] offline semantic chain requirements."""

    def test_require_with_illegal_backend_name_never_matches(self):
        # A typo'd require_backend fails the node at startup rather
        # than silently passing on some other live backend.
        live = "bbox_fill:yolov8s-world.pt"
        for illegal in ("clip_gpt", "BBox_Fill", "yolo", "bbox"):
            self.assertFalse(
                backend_matches_require(live, illegal), illegal)

    def test_require_backend_forbids_silent_stub_fallback(self):
        # [ST09-I S5.7-6] with require_backend configured, a backend
        # construction failure must surface as a NAMED error carrying
        # the original exception — the stub fallback would mask the
        # real cause (e.g. a user-site dependency gone missing, or a
        # network download attempt).
        import unittest.mock as mock

        import luggage_perception.semantic_segmenter as seg_mod

        def _boom(_prompts, _mapping, _conf, **_kwargs):
            raise ImportError("ultralytics", name="ultralytics")

        config = {"backend": "bbox_fill", "prompts": ["suitcase"],
                  "require_backend": "bbox_fill"}
        with mock.patch.dict(seg_mod._BACKENDS, {"bbox_fill": _boom}):
            with self.assertRaises(RuntimeError) as ctx:
                seg_mod.build_segmenter(config)
        self.assertIn("SEMANTIC_BACKEND_CONSTRUCTION_FAILED",
                      str(ctx.exception))
        self.assertIn("ultralytics", str(ctx.exception.__cause__))
        # Without require_backend the legacy debug fallback still
        # constructs a stub (and NAMES itself as a fallback).
        with mock.patch.dict(seg_mod._BACKENDS, {"bbox_fill": _boom}):
            seg = seg_mod.build_segmenter(
                {"backend": "bbox_fill", "prompts": ["suitcase"]})
        self.assertTrue(seg.last_stats["backend"].startswith(
            "stub(fallback:bbox_fill:"))

    def test_vendored_clip_load_gets_download_root_and_no_user_cache(self):
        import os

        env = os.environ.get("LUGGAGE_CLIP_VENDOR_DIR", "").strip()
        vendor = env if env and os.path.isdir(
            os.path.join(env, "clip_pkg")) else None
        if vendor is None:
            self.skipTest(
                "vendored CLIP not found; set LUGGAGE_CLIP_VENDOR_DIR")
        from luggage_perception.semantic_segmenter import (
            _setup_clip_vendor,
        )
        base = _setup_clip_vendor()
        self.assertEqual(os.path.normpath(base), os.path.normpath(vendor))
        import clip

        self.assertIn(
            os.sep + "vendor" + os.sep, clip.__file__, clip.__file__)
        # clip.load is wrapped so weights resolve from the vendor
        # (download_root), never a ~/.cache/clip symlink.
        self.assertTrue(getattr(
            clip.load, "_luggage_clip_vendor_load", False))


class TestTemporalHoldInstance(unittest.TestCase):
    """Replay of pickup observe stamps 4.752 s and 4.885 s."""

    BOX = (215, 99, 435, 243)

    def _labels(self):
        labels = np.zeros((360, 640), dtype=np.uint8)
        x1, y1, x2, y2 = self.BOX
        labels[y1:y2, x1:x2] = LABEL_CARGO
        # Arm pixels that entered the unbound cloud, outside the suitcase box.
        labels[73:231, 602:640] = LABEL_CARGO
        return labels

    def test_hold_fills_an_empty_instance_only_inside_its_bbox(self):
        labels = self._labels()
        inst = np.zeros(labels.shape, dtype=np.uint16)
        live = {
            "label": LABEL_CARGO, "prompt": "box", "confidence": 0.25,
            "bbox": list(self.BOX), "accepted": False,
        }
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "confidence": 0.5,
            "bbox": list(self.BOX), "held": True, "accepted": True,
        }
        _labels, dets, out = assign_temporal_hold_instance(
            labels, [live, hold], inst)
        self.assertGreater(int(out[99:243, 215:435].min()), 0)
        self.assertEqual(int(out[73:231, 602:640].max()), 0)
        self.assertEqual(len(set(out[out > 0].tolist())), 1)
        self.assertEqual(dets[1]["instance_id"], int(out[120, 300]))

    def test_two_live_boxes_are_not_merged_by_overlap(self):
        labels = np.zeros((40, 80), dtype=np.uint8)
        inst = np.zeros(labels.shape, dtype=np.uint16)
        labels[5:20, 5:25] = LABEL_CARGO
        labels[5:20, 30:55] = LABEL_CARGO
        inst[5:20, 5:25] = 1
        inst[5:20, 30:55] = 2
        # The boxes overlap in y and nearly in x. No hold, so ids stay.
        dets = [
            {"label": LABEL_CARGO, "prompt": "box", "bbox": [5, 5, 25, 20],
             "instance_id": 1},
            {"label": LABEL_CARGO, "prompt": "box", "bbox": [22, 5, 55, 20],
             "instance_id": 2},
        ]
        _labels, kept, out = assign_temporal_hold_instance(labels, dets, inst)
        self.assertEqual(int(out[10, 10]), 1)
        self.assertEqual(int(out[10, 40]), 2)
        self.assertEqual(kept[0]["instance_id"], 1)
        self.assertEqual(kept[1]["instance_id"], 2)

    def test_hold_does_not_copy_one_box_id_onto_another(self):
        labels = np.zeros((40, 90), dtype=np.uint8)
        inst = np.zeros(labels.shape, dtype=np.uint16)
        labels[5:20, 5:25] = LABEL_CARGO
        labels[5:20, 60:80] = LABEL_CARGO
        inst[5:20, 5:25] = 1
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "held": True,
            "bbox": [5, 5, 25, 20], "accepted": True,
        }
        other = {
            "label": LABEL_CARGO, "prompt": "box", "bbox": [60, 5, 80, 20],
            "instance_id": 2,
        }
        inst[5:20, 60:80] = 2
        _labels, dets, out = assign_temporal_hold_instance(
            labels, [hold, other], inst)
        self.assertEqual(int(out[10, 10]), 1)
        self.assertEqual(int(out[10, 70]), 2)
        self.assertEqual(dets[0]["instance_id"], 1)

    def test_bound_hold_drops_arm_pixels_from_the_cargo_selection(self):
        from luggage_perception.semantic_point_filter import (
            primary_cargo_instance_id)
        labels = self._labels()
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "held": True,
            "bbox": list(self.BOX), "accepted": True,
        }
        _labels, _dets, bound = assign_temporal_hold_instance(
            labels, [hold], np.zeros(labels.shape, dtype=np.uint16))
        arm = np.zeros(labels.shape, dtype=bool)
        arm[73:231, 602:640] = True
        self.assertTrue(np.all(bound[arm] == 0))
        pid = primary_cargo_instance_id(bound, labels == LABEL_CARGO)
        self.assertEqual(pid, int(bound[120, 300]))
        selected = (labels == LABEL_CARGO) & (bound == pid)
        self.assertFalse(selected[arm].any())
        self.assertGreater(int(selected.sum()), 0)

    def test_background_inside_the_hold_rectangle_stays_unlabeled(self):
        labels = np.zeros((30, 40), dtype=np.uint8)
        labels[8:12, 8:12] = LABEL_CARGO
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "held": True,
            "bbox": [2, 2, 28, 20], "accepted": True,
            "instance_source": "temporal_hold",
            "source_stamp": 4.752,
            "target_id": "pickup_box_0001_standard",
        }
        _labels, dets, out = assign_temporal_hold_instance(
            labels, [hold], np.zeros(labels.shape, dtype=np.uint16))
        self.assertEqual(int(out[3, 3]), 0)
        self.assertGreater(int(out[10, 10]), 0)
        self.assertEqual(dets[0]["instance_source"], "temporal_hold")
        self.assertEqual(dets[0]["source_stamp"], 4.752)
        self.assertEqual(dets[0]["target_id"], "pickup_box_0001_standard")

    def test_live_box_and_its_hold_share_one_id(self):
        labels = self._labels()
        inst = np.zeros(labels.shape, dtype=np.uint16)
        x1, y1, x2, y2 = self.BOX
        inst[y1:y2, x1:x2] = 1
        live = {
            "label": LABEL_CARGO, "prompt": "box", "bbox": list(self.BOX),
            "instance_id": 1, "accepted": True,
        }
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "held": True,
            "bbox": list(self.BOX), "accepted": True,
        }
        _labels, dets, out = assign_temporal_hold_instance(
            labels, [live, hold], inst)
        self.assertEqual(int(out[120, 300]), 1)
        self.assertEqual(dets[0]["instance_id"], 1)
        self.assertEqual(dets[1]["instance_id"], 1)
        self.assertEqual(len(set(out[out > 0].tolist())), 1)

    def test_new_hold_id_does_not_collide_with_an_existing_id(self):
        labels = np.zeros((20, 40), dtype=np.uint8)
        inst = np.zeros(labels.shape, dtype=np.uint16)
        labels[2:8, 2:8] = LABEL_CARGO
        inst[2:8, 2:8] = 3
        labels[2:8, 20:30] = LABEL_CARGO
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "held": True,
            "bbox": [20, 2, 30, 8], "accepted": True,
        }
        _labels, dets, out = assign_temporal_hold_instance(labels, [hold], inst)
        self.assertEqual(int(out[4, 4]), 3)
        self.assertEqual(int(out[4, 24]), 4)
        self.assertEqual(dets[0]["instance_id"], 4)

    def test_gate_hold_keeps_the_previous_measure_identity(self):
        from luggage_perception.detection_temporal_gate import (
            DetectionTemporalGate)
        gate = DetectionTemporalGate(
            window_size=3, min_frames=2, min_positive_ratio=0.5)
        labels = np.zeros((20, 20), dtype=np.uint8)
        labels[2:10, 2:10] = LABEL_CARGO
        det = {
            "label": LABEL_CARGO, "prompt": "box", "bbox": [2, 2, 10, 10],
            "accepted": True, "confidence": 0.9,
        }
        rgb = np.zeros((20, 20, 3), dtype=np.uint8)
        gate.apply(labels, [det], rgb, stamp=4.752,
                   target_id="pickup_box_0001_standard")
        gate.apply(labels, [det], rgb, stamp=4.800,
                   target_id="pickup_box_0001_standard")
        _out, dets, stats = gate.apply(
            np.zeros_like(labels), [], rgb, stamp=4.885,
            target_id="pickup_box_0001_standard")
        self.assertTrue(stats["held"])
        hold = [item for item in dets if item.get("held")][0]
        self.assertEqual(hold["instance_source"], "temporal_hold")
        self.assertEqual(hold["source_stamp"], 4.800)
        self.assertEqual(hold["target_id"], "pickup_box_0001_standard")

    def test_hold_only_frame_is_continuity_not_a_new_measure(self):
        from luggage_perception.semantic_segmenter import (
            observation_source_for_detections)
        hold = {
            "label": LABEL_CARGO, "prompt": "temporal_hold", "held": True,
            "instance_id": 7, "instance_source": "temporal_hold",
        }
        self.assertEqual(
            observation_source_for_detections([hold], "measure"), "hold_track")
        live = {"label": LABEL_CARGO, "prompt": "box", "bbox": list(self.BOX)}
        self.assertEqual(
            observation_source_for_detections([live, hold], "measure"),
            "measure")

    def test_current_bottom_band_does_not_cover_the_arm_pixels(self):
        from luggage_perception.semantic_segmenter import row_band_mask
        # self_body_row_start_frac 0.85 on a 360-row frame starts at y=306.
        # The extra points project to y 73-230, x 602-639.
        band = row_band_mask((360, 640), 0.85)
        self.assertFalse(band[73:231, 602:640].any())
        self.assertTrue(band[320:, :].any())


def test_rgb_encoding_contract():
    from luggage_perception.semantic_segmenter import normalize_rgb_image, _rgb_to_ultralytics_bgr
    rgb = np.full((3, 4, 3), [255, 0, 0], dtype=np.uint8)
    assert normalize_rgb_image(rgb, 'rgb8') is rgb
    bgr = _rgb_to_ultralytics_bgr(rgb)
    assert bgr.flags.c_contiguous
    assert np.array_equal(bgr[0, 0], [0, 0, 255])
    assert np.array_equal(normalize_rgb_image(bgr, 'bgr8'), rgb)
    mono = rgb[..., 0]
    assert _rgb_to_ultralytics_bgr(mono) is mono


def test_predictor_channel_boundaries():
    import time
    from types import SimpleNamespace
    from unittest.mock import Mock
    from luggage_perception.semantic_segmenter import BboxFillSegmenter, YoloWorldSam2Segmenter
    rgb = np.full((3, 4, 3), [255, 0, 0], dtype=np.uint8)
    def tensor(values):
        value = Mock()
        value.cpu.return_value.numpy.return_value = np.asarray(values)
        value.__len__ = Mock(return_value=len(values))
        return value
    for cls in (BboxFillSegmenter, YoloWorldSam2Segmenter):
        seg = cls.__new__(cls)
        seg._time = time
        seg._device = 'cpu'
        seg.confidence_threshold = 0.2
        seg.robot_arm_confidence_threshold = 0.5
        seg._last_stats = {'backend': 'test'}
        seg.prompts = ['suitcase']
        seg.class_mapping = {'suitcase': LABEL_CARGO}
        predictor = Mock()
        seg._model = seg._yolo = predictor
        predictor.predict.return_value = []
        if cls is YoloWorldSam2Segmenter:
            predictor.predict.return_value = [SimpleNamespace(boxes=SimpleNamespace(
                xyxy=tensor([[0, 0, 4, 3]]), cls=tensor([0]), conf=tensor([0.8])))]
            seg._sam2_predictor = Mock()
            seg._sam2_predictor.predict.return_value = (np.ones((1, 3, 4), dtype=bool), None, None)
        seg.segment(rgb)
        actual = predictor.predict.call_args.args[0]
        assert actual.flags.c_contiguous
        assert np.array_equal(actual[0, 0], [0, 0, 255])
        if cls is YoloWorldSam2Segmenter:
            assert seg._sam2_predictor.set_image.call_args.args[0] is rgb


def test_nested_border_and_coincident_prompt_selection():
    from luggage_perception.semantic_segmenter import unaccept_border_cargo_when_inner_exists
    def det(bbox, confidence):
        return dict(bbox=bbox, confidence=confidence, label=LABEL_CARGO, accepted=True)
    scene = det([190, 2, 640, 302], .8)
    pedestal = det([494, 62, 640, 310], .6)
    suitcase = det([198, 72, 504, 276], .719)
    coincident = det([199, 73, 503, 275], .347)
    unaccept_border_cargo_when_inner_exists([scene, pedestal, suitcase, coincident], (360, 640))
    assert suitcase['accepted']
    assert not any(d['accepted'] for d in [scene, pedestal, coincident])


def _bbox_fill_with_predictor(side_effects):
    import time
    from types import SimpleNamespace
    from unittest.mock import Mock
    from luggage_perception.semantic_segmenter import BboxFillSegmenter
    seg = BboxFillSegmenter.__new__(BboxFillSegmenter)
    seg._time = time
    seg._device = 'cpu'
    seg.confidence_threshold = 0.2
    seg.robot_arm_confidence_threshold = 0.5
    seg._last_stats = {'backend': 'test'}
    seg.prompts = ['suitcase', 'unknown thing']
    seg.class_mapping = {'suitcase': LABEL_CARGO, 'unknown thing': LABEL_UNKNOWN}
    predictor = Mock()
    seg._model = predictor

    def frame(boxes, cls, confs):
        def tensor(values):
            value = Mock()
            value.cpu.return_value.numpy.return_value = np.asarray(values)
            value.__len__ = Mock(return_value=len(values))
            return value
        return [SimpleNamespace(boxes=SimpleNamespace(
            xyxy=tensor(boxes), cls=tensor(cls), conf=tensor(confs)))]
    predictor.predict.side_effect = [frame(*s) for s in side_effects]
    return seg, predictor


def test_bbox_fill_mirror_rescue_maps_bbox_back_to_upright():
    rgb = np.zeros((8, 10, 3), np.uint8)
    rgb[:, 5:] = 200
    seg, predictor = _bbox_fill_with_predictor([
        ([], [], []),
        ([[1., 0., 4., 8.]], [0], [0.8]),
    ])
    label_map, detections = seg.segment(rgb)
    assert predictor.predict.call_count == 2
    mirrored_input = predictor.predict.call_args_list[1].args[0]
    assert np.array_equal(mirrored_input, np.ascontiguousarray(rgb[:, ::-1])[..., ::-1])
    assert len(detections) == 1
    assert detections[0]['label'] == LABEL_CARGO
    assert detections[0]['confidence'] == 0.8
    assert detections[0]['bbox'] == [6, 0, 9, 8]
    assert (label_map[0:8, 6:9] == LABEL_CARGO).all()
    assert (label_map[:, :6] == LABEL_BACKGROUND).all()
    assert seg._last_stats['n_cargo_mirror_pass'] == 1
    assert seg._last_stats['stage_ms']['mirror_pass'] >= 0.0


def test_bbox_fill_no_mirror_pass_when_upright_finds_cargo():
    rgb = np.zeros((8, 10, 3), np.uint8)
    seg, predictor = _bbox_fill_with_predictor([
        ([[1., 1., 9., 7.]], [0], [0.9]),
    ])
    label_map, detections = seg.segment(rgb)
    assert predictor.predict.call_count == 1
    assert len(detections) == 1
    assert seg._last_stats['n_cargo_mirror_pass'] == 0


def test_bbox_fill_mirror_pass_stays_empty_on_negative_frames():
    rgb = np.zeros((8, 10, 3), np.uint8)
    seg, predictor = _bbox_fill_with_predictor([([], [], []), ([], [], [])])
    label_map, detections = seg.segment(rgb)
    assert predictor.predict.call_count == 2
    assert detections == []
    assert (label_map == LABEL_BACKGROUND).all()
    assert seg._last_stats['n_cargo_mirror_pass'] == 0


def test_bbox_fill_mirror_pass_does_not_invent_cargo_from_other_labels():
    rgb = np.zeros((8, 10, 3), np.uint8)
    seg, predictor = _bbox_fill_with_predictor([
        ([], [], []),
        ([[1., 1., 9., 7.]], [1], [0.9]),
    ])
    label_map, detections = seg.segment(rgb)
    assert predictor.predict.call_count == 2
    assert detections == []
    assert (label_map == LABEL_BACKGROUND).all()
    assert seg._last_stats['n_cargo_mirror_pass'] == 0


def test_mirror_does_not_replace_upright_arm_pixels():
    seg, _ = _bbox_fill_with_predictor([
        ([[6., 0., 9., 8.]], [1], [0.9]),
        ([[1., 0., 4., 8.]], [0], [0.9]),
    ])
    seg.class_mapping['unknown thing'] = LABEL_ROBOT_ARM
    labels, detections = seg.segment(np.zeros((8, 10, 3), np.uint8))
    assert [d['label'] for d in detections] == [LABEL_ROBOT_ARM]
    assert (labels[:, 6:9] == LABEL_ROBOT_ARM).all()
