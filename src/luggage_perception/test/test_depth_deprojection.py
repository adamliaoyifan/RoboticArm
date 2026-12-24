import unittest

import numpy as np

from luggage_perception.depth_deprojection import depth_to_camera_xyz


class TestSpawnVisualMatch(unittest.TestCase):
    def test_depth_unproject_optical_z(self):
        depth = np.full((10, 10), 1.0, dtype=np.float64)
        depth[0, 0] = 0.0
        pts = depth_to_camera_xyz(depth, fx=100.0, fy=100.0, cx=5.0, cy=5.0,
                                  stride=1)
        self.assertGreater(len(pts), 50)
        self.assertTrue(np.allclose(pts[:, 2], 1.0))
