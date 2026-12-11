import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/pointcloud/scripts'))
from cargo_plane_partition import _cluster_by_planes, _mask_under_deck


def test_plane_clusters_partition_input_without_reusing_points():
    x = np.linspace(0., 1., 120)
    low = np.column_stack((x, np.zeros(120), np.zeros(120)))
    high = low + (0., 0., 1.)
    points = np.vstack((low, high))
    clusters = _cluster_by_planes(points, [dict(normal=[0., 0., 1.], d=0.),
                                          dict(normal=[0., 0., 1.], d=0.)], .01)
    assert len(clusters) == 2
    assert np.array_equal(clusters[0], low)
    assert np.array_equal(clusters[1], high)


def test_deck_filter_retains_small_inputs_and_filters_supported_clouds():
    points = np.column_stack((np.zeros(240), np.zeros(240), np.arange(240)))
    assert np.array_equal(_mask_under_deck(points, 99., 1.), points[100:])
    assert _mask_under_deck(points, 200., 0.) is points
    assert _mask_under_deck(points, None, 0.) is points
