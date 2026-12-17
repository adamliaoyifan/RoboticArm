"""Offline OCC behaviour tests, independent of MCAP, ROS and recorded evidence."""
import unittest

import cv2
import numpy as np

from grid_planes import GridSettings, extract_grid
from luggage_surface_geometry.grid import grow
from prescan import layouts
from recording import ORIGIN, STEP


class GridPlanes(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        self.y, self.x = np.indices((60, 90))

    def test_step_and_hole_in_all_layouts(self):
        left = self.x + self.y*.5 < 60
        layer = np.where(left, 75.2, 76.2)
        noise = np.random.default_rng(316).normal(0, .3, layer.shape)
        height = np.ceil(layer + noise)*STEP
        height[15:20, 14:20] = np.nan
        outputs = list(layouts(height, GridSettings()))
        self.assertEqual(len(outputs), 8)
        reference, planes, _ = outputs[0]
        self.assertEqual(len(planes), 2)
        for maps, params, _ in outputs:
            self.assertEqual(params, planes)
            for key in ('core', 'residual_mm', 'labels'):
                np.testing.assert_array_equal(maps[key], reference[key])
        labels = reference['labels']
        self.assertFalse(labels[np.isnan(height)].any())
        for side in (left, ~left):
            self.assertGreater(max(np.mean(labels[side] == i) for i in (1, 2)), .90)

    def test_quantised_incline_and_equation_in_container_xy(self):
        height = np.ceil(68 + .07*self.x)*STEP
        maps, patches = extract_grid(height, self.x, self.y)
        self.assertEqual(len(patches), 1)
        self.assertGreater(patches[0]['cells'], .95*height.size)
        self.assertGreater(patches[0]['peak_to_valley_mm'], 50)
        self.assertAlmostEqual(patches[0]['tilt_deg'], 4., delta=.2)
        a, b, c = patches[0]['abc_m']
        z_fit = a*(ORIGIN[0]+(self.x+.5)*STEP) + b*(ORIGIN[1]+(self.y+.5)*STEP) + c
        covered = maps['labels'] == 1
        np.testing.assert_allclose(maps['residual_mm'][covered],
                                   (height-z_fit)[covered]*1000, atol=1e-9)

    def test_gap_equal_area_and_unobserved(self):
        height = np.full(self.x.shape, .7)
        height[:, 44:46] = np.nan
        for maps, planes, _ in layouts(height, GridSettings()):
            self.assertEqual(len(planes), 2)
            self.assertTrue(np.all(maps['labels'][:, :44] == 1))
            self.assertTrue(np.all(maps['labels'][:, 46:] == 2))
            self.assertFalse(maps['labels'][:, 44:46].any())
        height.fill(np.nan)
        maps, planes = extract_grid(height, self.x, self.y)
        self.assertEqual(planes, [])
        self.assertFalse(maps['labels'].any())

    def test_growth_cannot_take_a_contested_column(self):
        for seeds in [(self.x < 44, self.x > 44), (self.x > 44, self.x < 44)]:
            height_bins = np.full(self.x.shape, 70.)
            for region in grow(self.x, self.y, height_bins, seeds, GridSettings(), cell_m=STEP):
                self.assertFalse(region[:, 44].any())

    def test_invalid_input_is_not_silently_quantised(self):
        for v in (.755, np.inf, -.01):
            with self.assertRaises(ValueError):
                extract_grid(np.full(self.x.shape, v), self.x, self.y)


if __name__ == '__main__':
    unittest.main()
