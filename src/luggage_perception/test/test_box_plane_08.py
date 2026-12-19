"""Visible edge experiments keep the input contour and yaw contract."""

import numpy as np

from luggage_perception.dynamic_top_surface import _convex_hull, _min_area_rectangle
from luggage_perception.eval.box_plane_accuracy import refine_visible_edges


def contour(width=.55, height=.4):
    t = np.linspace(-.49, .49, 50)
    x, y = t * width, t * height
    return np.vstack([np.column_stack((x, np.full_like(x, sign * height / 2)))
                      for sign in (-1, 1)] +
                     [np.column_stack((np.full_like(y, sign * width / 2), y))
                      for sign in (-1, 1)])


def test_rotated_single_edge_outlier():
    points = np.vstack([contour(), [.30, 0]])
    points = points @ np.array([[.8, .6], [-.6, .8]]) + [1., 2.]
    original = _min_area_rectangle(_convex_hull(points))
    yaw, a, b, center = refine_visible_edges(points, original)
    assert yaw == original[0]
    assert max(original[1:3]) > .57
    np.testing.assert_allclose(sorted([a, b]), [.4, .55], atol=.0001)
    np.testing.assert_allclose(center, [1., 2.], atol=.0001)


def test_missing_corner_keeps_visible_samples_unchanged():
    points = contour()
    visible = points[points.sum(axis=1) < .26]
    snapshot = visible.copy()
    rectangle = _min_area_rectangle(_convex_hull(visible))
    _, a, b, _ = refine_visible_edges(visible, rectangle)
    np.testing.assert_allclose(sorted([a, b]), [.4, .55])
    np.testing.assert_array_equal(snapshot, visible)


def test_yaw_validity_threshold_crossing_keeps_original():
    original = (0., .46, .41, (0., 0.))
    assert refine_visible_edges(contour(.46, .39), original) is original


def test_sparse_or_repeated_edge_falls_back():
    original = (0., .55, .4, (0., 0.))
    points = contour()
    sparse = np.vstack([points[:159], np.repeat(points[158:159], 30, axis=0)])
    assert refine_visible_edges(sparse, original) is original
    assert refine_visible_edges(points[:150], original) is original
