"""Deterministic container-frame fits on already segmented top samples."""
import math

import numpy as np
import pytest

from luggage_perception.dynamic_top_surface import (
    bearing_from_top_samples, fit_robust_top_plane, signed_end_direction_from_top_plane)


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


def test_execute_includes_exact_floor_and_rejects_the_next_lower_angle():
    def measure(tilt):
        normal = (math.sin(tilt), 0., math.cos(tilt))
        return signed_end_direction_from_top_plane(normal, [1., 0.], .5, 0.)[0]

    assert measure(.005) == 0.
    assert measure(math.nextafter(.005, 0.)) is None


@pytest.mark.parametrize('tilt,execute,prepare', [
    (.0049966, False, False), (.0050001, True, False), (.00539, True, False),
    (.0054999, True, False), (.0055001, True, True)])
def test_bearing_entry_margin_preserves_fresh_execute_gate(tilt, execute, prepare):
    points = samples()
    points[:, 2] = .78 - math.tan(tilt)*points[:, 0]
    args = points, [1., 0.], .02
    default = bearing_from_top_samples(*args)
    assert bool(default) == execute
    assert bool(bearing_from_top_samples(*args, bearing_policy='prepare')) == prepare
    assert bearing_from_top_samples(*args, bearing_policy='execute') == default


@pytest.mark.parametrize('side', [(1, 0), (-1, 0), (0, 1), (0, -1)])
def test_prepare_refits_each_edge_in_box_frame(side):
    # One edge lifts the fit above the entry floor. Losing just that edge
    # leaves a slope below the Execute floor. Rotate away from the grid axes.
    i, j = np.indices((16, 10))
    u, v = (i.ravel()-7.5)*.02, (j.ravel()-4.5)*.02
    a, b = side
    distance = a*u + b*v
    edge = distance == distance.max()
    z = .78 - .0049*u - edge*(a*.0011 if a else .013*u)
    axis = np.array([.8, .6])
    points = np.column_stack((.8*u-.6*v, .6*u+.8*v, z))
    variance = np.full(len(points), .0001**2)
    assert fit_robust_top_plane(points, pitch=.02).tilt_rad > .0055
    assert bearing_from_top_samples(points, axis, .02, variances=variance)
    assert bearing_from_top_samples(points[~edge], axis, .02) is None
    assert bearing_from_top_samples(points, axis, .02, variances=variance,
                                    bearing_policy='prepare') is None


def test_erosion_uses_execute_floor_and_original_footprint():
    points = samples()
    points[:, 2] = .78 - .0053*points[:, 0] - .001*(points[:, 0] > .23)
    args = points, [1., 0.], .02
    nominal = bearing_from_top_samples(*args)
    assert nominal
    assert bearing_from_top_samples(*args, bearing_policy='prepare') == nominal
    # Exactly 60% at nominal size, less after any single strip is removed.
    area = len(points)*.02**2/.6
    assert bearing_from_top_samples(*args, footprint_area_m2=area) == nominal
    assert bearing_from_top_samples(*args, footprint_area_m2=area, bearing_policy='prepare') is None


def test_prepare_rejects_opposite_signed_end_even_when_all_fits_qualify():
    # The high first row reverses the slope of the other four rows.
    pitch = 1./64
    i, j = np.indices((5, 4)).reshape(2, -1)
    z = .78 + pitch*.012*np.array([5., 0., 1.5, .5, 2.])[i]
    points = np.column_stack((i*pitch, j*pitch, z))
    assert bearing_from_top_samples(points, [1., 0.], pitch)['yaw_rad'] == 0.
    for keep, yaw in ((i > 0, math.pi), (i < 4, 0.), (j > 0, 0.), (j < 3, 0.)):
        assert bearing_from_top_samples(points[keep], [1., 0.], pitch)['yaw_rad'] == yaw
    assert bearing_from_top_samples(points, [1., 0.], pitch, bearing_policy='prepare') is None
