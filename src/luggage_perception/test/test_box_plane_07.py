"""Synthetic calibration and exact fallback checks for offline plane weighting."""

import numpy as np
import pytest

from luggage_perception.dynamic_top_surface import _fit_plane_lsq
from luggage_perception.eval.box_plane_accuracy import (
    calibration_weights,
    fit_depth_weighted,
)


def test_calibration_frame_count_and_variance_floor():
    samples = np.arange(5)[:, None] * np.tile([-1, 1], 50)
    np.testing.assert_allclose(calibration_weights(samples), [1, 1, 1/4, 1/9, 1/16])
    with pytest.raises(ValueError):
        calibration_weights(samples[:, :-1])


@pytest.mark.parametrize("weights,last_depth", [
    (None, 1.2),
    (np.ones(5), 1.2),
    (np.arange(1, 6), 1.400001),
    (np.arange(1, 6), 0.599999),
])
def test_unweighted_fallback(weights, last_depth):
    points = np.array([[0, 0, 0], [0, 1, 0], [1, 0, 0], [1, 1, .05]])
    fit = fit_depth_weighted(points, [.6, .9, 1.4, last_depth], weights)
    normal, offset = _fit_plane_lsq(points)
    np.testing.assert_array_equal(fit[0], normal)
    assert fit[1] == offset


def test_interpolation_keeps_every_inlier():
    points = np.array([[0, 0, 0], [0, 1, 0], [1, 0, 0], [1, 1, .05]])
    normal, offset = fit_depth_weighted(points, [.6, .7, .8, 1.4], [1, .5, .4, .3, .1])
    center = np.average(points, axis=0, weights=[1, .75, .5, .1])
    _, _, vt = np.linalg.svd((points - center) * np.sqrt([1, .75, .5, .1])[:, None])
    expected = vt[-1] * np.sign(vt[-1, 2])
    np.testing.assert_allclose(normal, expected)
    assert offset == pytest.approx(-expected @ center)
