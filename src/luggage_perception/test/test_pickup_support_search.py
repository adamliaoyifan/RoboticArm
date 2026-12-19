import numpy as np
import pytest

from luggage_perception.eval.pickup_geometry import reference_map, stencil
from luggage_perception.suction_footprint_containment import check_footprint_containment


@pytest.mark.parametrize('angle', range(0, 90, 15))
@pytest.mark.parametrize('phase', (0., .5))
def test_polygon_oracle(angle, phase):
    cells = np.ones((85, 80), bool)
    cells[25, 25] = False
    grid = reference_map(cells, 21., angle, phase)
    for i,j in np.random.default_rng(42).integers([0, 0], cells.shape, size=(90, 2)):
        expected = check_footprint_containment(
            cells, origin_uv=(0., 0.), cell_size_m=.005,
            center_uv=(np.array([i,j])+phase)*.005, yaw_rad=np.deg2rad(angle),
            footprint_size_xy_m=(.18, .18), boundary_margin_m=.015)
        assert grid[i,j] == expected.contained


def test_exact_tangency_excludes_neighbours():
    assert stencil(21., 0, 0.).sum() == 42**2
    assert stencil(21., 0, .5).sum() == 43**2
    exact = np.ones((42, 42), bool)
    assert reference_map(exact, 21., 0, 0.).sum() == 1
    assert not reference_map(exact, 21., 0, .5).any()
