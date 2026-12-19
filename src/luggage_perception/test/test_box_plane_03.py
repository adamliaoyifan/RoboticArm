"""Verify which plane fits retain the original SVD result."""

from unittest.mock import patch

import numpy as np
import pytest

from luggage_perception.dynamic_top_surface import _fit_plane_lsq


@pytest.mark.parametrize("ratio, fallback", [
    (0, True),
    (0.9e-10, True),
    (1.1e-10, False),
])
def test_relative_eigenvalue_gap(ratio, fallback):
    y = np.sqrt(ratio)
    points = np.array([[1, 0, 0], [-1, 0, 0], [0, y, 0], [0, -y, 0]])
    with patch.object(np.linalg, "svd", wraps=np.linalg.svd) as svd:
        normal, offset = _fit_plane_lsq(points)
    assert svd.called == fallback
    np.testing.assert_allclose(points @ normal + offset, 0)


def test_repeated_points_use_svd():
    with patch.object(np.linalg, "svd", wraps=np.linalg.svd) as svd:
        normal, offset = _fit_plane_lsq(np.ones((4, 3)))
    svd.assert_called_once()
    assert np.sum(normal) + offset == 0


@pytest.mark.parametrize("scale", [1., 1e-70])
def test_tilted_plane(scale):
    points = scale * np.array([[0, 0, 1], [1, 0, 2], [0, 1, 2], [1, 1, 3]])
    normal, offset = _fit_plane_lsq(points)
    np.testing.assert_allclose(normal, np.array([-1, -1, 1]) / np.sqrt(3))
    np.testing.assert_allclose(offset / scale, -1 / np.sqrt(3))


def test_solver_error_and_invalid_input():
    points = np.eye(3)
    with patch.object(np.linalg, "eigh", side_effect=np.linalg.LinAlgError):
        normal, offset = _fit_plane_lsq(points)
    np.testing.assert_allclose(points @ normal + offset, 0, atol=1e-14)
    points[0, 0] = np.nan
    assert _fit_plane_lsq(points) == (None, None)
