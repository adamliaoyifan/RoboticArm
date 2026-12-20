"""Deterministic container-frame fits on already segmented top samples."""
import math

import numpy as np
import pytest

from luggage_perception.dynamic_top_surface import (
    bearing_from_top_samples, fit_robust_top_plane)


def samples():
    x, y = np.indices((25, 20))
    x, y = (x - 12) * .02, (y - 9.5) * .02
    return np.column_stack((x.ravel(), y.ravel(), (.78 - .007*x).ravel()))


def test_robust_plane_rejects_bevel_and_evaluates_at_requested_center():
    points = samples()
    bevel = points[:, 1] < -.16
    points[bevel, 2] -= .021
    # Uneven sampling must not move the reported centre.
    points = points[points[:, 0] < .2]
    original = points.copy()
    fits = [fit_robust_top_plane(points, pitch=.02, center_xy_container=(0., 0.))
            for _ in range(2)]
    fit, repeated = fits
    np.testing.assert_array_equal(points, original)
    np.testing.assert_array_equal(fit.inlier_mask, points[:, 1] >= -.16)
    np.testing.assert_array_equal(fit.normal_container, repeated.normal_container)
    np.testing.assert_array_equal(fit.inlier_mask, repeated.inlier_mask)
    assert fit.plane_z_at_center_container == pytest.approx(.78)
    assert fit.tilt_rad == pytest.approx(math.atan(.007))
    assert fit.inlier_ratio == pytest.approx(.9)
    assert fit.mean_var_z_m2 is None
    assert fit.plane_rms_m < 1e-12
    assert fit.normal_container[2] > 0
    residual = points[fit.inlier_mask] @ fit.normal_container + fit.offset
    np.testing.assert_allclose(residual, 0., atol=1e-12)


def test_variance_downweights_unstable_columns_without_hiding_their_residuals():
    points = samples()
    noisy = points[:, 1] > .08
    points[noisy, 2] += .003
    plain = fit_robust_top_plane(points, pitch=.02)
    weighted = fit_robust_top_plane(points, pitch=.02, variances=noisy * .0001)
    assert abs(weighted.normal_container[1]) < abs(plain.normal_container[1]) / 10
    assert weighted.mean_var_z_m2 == pytest.approx(.00003)
    assert weighted.plane_rms_m > .001
    assert weighted.inlier_ratio == 1.


@pytest.mark.parametrize('damage', ['nonfinite', 'collinear', 'variance', 'shape', 'pitch'])
def test_invalid_plane_samples_are_indeterminate(damage):
    points = samples()
    variance = np.zeros(len(points))
    if damage == 'nonfinite':
        points[0, 2] = np.nan
    if damage == 'collinear':
        points[:, 1] = .04
    if damage == 'variance':
        variance[0] = -1.
    if damage == 'shape':
        variance = variance[:-1]
    assert fit_robust_top_plane(points, pitch=0. if damage == 'pitch' else .02,
                                variances=variance) is None


def test_short_run_after_trimming_cannot_determine_an_end():
    points = samples()
    core = points[(points[:, 0] >= 0) & (points[:, 0] <= .02)]
    spur = points[:4].copy()
    spur[:, 2] -= .018
    assert bearing_from_top_samples(np.vstack((core, spur)), [1., 0., 0.], .02) is None
