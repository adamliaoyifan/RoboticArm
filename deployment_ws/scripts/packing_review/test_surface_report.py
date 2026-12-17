"""Run in the sourced packing_review environment against the five saved inputs."""
import ast
from collections import Counter
import csv
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from packing_review import surface_report as report


class SurfaceReportTest(unittest.TestCase):
    def test_uniform_translation_has_zero_spatial_residual(self):
        regions = np.ones((2, 20, 20), dtype=bool)
        depths = np.stack([np.full((20, 20), z) for z in (999, 1001)])
        metrics = report.temporal_metrics(depths, regions, [100, 0, 10, 0, 100, 10])
        self.assertEqual(metrics['interior_pixels'], 100)
        self.assertAlmostEqual(metrics['temporal_normal_rms_mm'], 1)
        self.assertAlmostEqual(metrics['spatial_mean_surface_rms_mm'], 0)

    def test_same_first_failures_as_capture(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(report, 'OUTPUT', Path(directory)):
            report.main()
            summary = json.loads((report.OUTPUT/'summary.json').read_text())
            with (report.OUTPUT/'windows.csv').open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 2265)
            self.assertEqual(len({(r['stamp_ns'], r['candidate_id']) for r in rows}), 2265)
            expected = (report.SOURCE/'id-comparison.log').read_text().splitlines()[1:6]
            for frame, line in zip(summary['frames'], expected, strict=True):
                stamp, total, accepted, _, rest = line.split(maxsplit=4)
                counts = ast.literal_eval(rest.split('(', 1)[1].split(')', 1)[0])
                self.assertEqual(frame['stamp_ns'], int(stamp))
                self.assertEqual(frame['windows'], int(total))
                self.assertEqual(frame['accepted'], int(accepted))
                selected = [r for r in rows if r['stamp_ns'] == stamp]
                self.assertEqual(Counter('SUCTION_REJECT_'+r['first_failure'] for r in selected), counts)
                with np.load(report.OUTPUT/f'grid-{stamp}.npz') as grid:
                    ni, nj = grid['smooth_h'].shape
                    self.assertTrue(all(0 <= int(r['i']) < ni and 0 <= int(r['j']) < nj for r in selected))
