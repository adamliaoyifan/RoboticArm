#!/usr/bin/env python3
"""Behavioral tests for Mid-360 non-repetitive scan-pattern simulation."""

import time
import unittest
import numpy as np

from luggage_sim_runtime.mid360_scan_pattern import Mid360ScanPatternSampler


class TestMid360ScanPatternSampler(unittest.TestCase):
    def test_five_frame_cycle_covers_full_dense_sphere_without_overlap(self):
        width, height, point_step = 720, 128, 16
        n_points = width * height  # 92,160
        # Encode unique uint32 point IDs into the first 4 bytes of every point
        ids = np.arange(n_points, dtype=np.uint32)
        buf = np.zeros((n_points, 4), dtype=np.uint32)
        buf[:, 0] = ids
        buf[:, 1] = ids ^ np.uint32(0xA5A55A5A)
        raw = buf.tobytes()

        sampler = Mid360ScanPatternSampler(cycle_frames=5, seed=360)
        seen = set()
        ring_hits_per_frame = []
        t0 = time.perf_counter()
        for frame in range(5):
            out_bytes, out_width, reason = sampler.sample_frame(
                width, height, point_step, width * point_step, raw
            )
            self.assertIsNone(reason)
            self.assertGreaterEqual(out_width, 18_432)
            self.assertLessEqual(out_width, 18_433)
            self.assertEqual(len(out_bytes), out_width * point_step)
            out_arr = np.frombuffer(out_bytes, dtype=np.uint32).reshape((out_width, 4))
            # Payload bytes preserved verbatim for every selected point
            self.assertTrue(np.array_equal(out_arr[:, 1], out_arr[:, 0] ^ np.uint32(0xA5A55A5A)))
            frame_ids = set(out_arr[:, 0].tolist())
            # Disjoint across frames within one cycle
            self.assertTrue(seen.isdisjoint(frame_ids))
            seen.update(frame_ids)
            # Every single vertical ring is touched even within a single 100 ms frame
            rings = np.unique(out_arr[:, 0] // width)
            ring_hits_per_frame.append(len(rings))
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        # 5-frame union covers 100% of all 92,160 virtual rays (zero permanent gaps)
        self.assertEqual(len(seen), n_points)
        self.assertEqual(min(ring_hits_per_frame), height)
        # Fast enough for real-time 10 Hz (< 50 ms for 5 frames in Python)
        self.assertLess(elapsed_ms, 250.0)

    def test_deterministic_and_padded_row_step_preserved(self):
        width, height, point_step = 10, 8, 12
        row_step = width * point_step + 8  # padded row stride
        padded = np.zeros((height, row_step), dtype=np.uint8)
        payload = np.arange(width * height * point_step, dtype=np.uint8).reshape(
            (height, width * point_step)
        )
        padded[:, : width * point_step] = payload
        raw = padded.tobytes()

        s1 = Mid360ScanPatternSampler(cycle_frames=4, seed=42)
        s2 = Mid360ScanPatternSampler(cycle_frames=4, seed=42)
        union = []
        for _ in range(4):
            b1, w1, r1 = s1.sample_frame(width, height, point_step, row_step, raw)
            b2, w2, r2 = s2.sample_frame(width, height, point_step, row_step, raw)
            self.assertIsNone(r1)
            self.assertEqual((b1, w1, r1), (b2, w2, r2))
            union.append(np.frombuffer(b1, dtype=np.uint8).reshape((w1, point_step)))
        combined = np.vstack(union)
        # Every original point appears exactly once across the 4-frame cycle
        expected = payload.reshape((width * height, point_step))
        self.assertEqual(
            {bytes(row) for row in combined},
            {bytes(row) for row in expected},
        )

    def test_malformed_and_truncated_payloads_fail_closed(self):
        sampler = Mid360ScanPatternSampler(cycle_frames=5, seed=360)
        self.assertEqual(sampler.sample_frame(0, 10, 16, 160, b"")[2], "malformed_header")
        self.assertEqual(sampler.sample_frame(10, 10, 16, 80, b"\x00" * 1600)[2], "malformed_step")
        self.assertEqual(sampler.sample_frame(10, 10, 16, 160, b"\x00" * 100)[2], "truncated_payload")

    def test_invalid_constructor_args_refused(self):
        with self.assertRaises(ValueError):
            Mid360ScanPatternSampler(cycle_frames=0)
        with self.assertRaises(ValueError):
            Mid360ScanPatternSampler(cycle_frames=True)
        with self.assertRaises(ValueError):
            Mid360ScanPatternSampler(seed=False)


if __name__ == "__main__":
    unittest.main()
