from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_mapping.placement_surface import PlacementPlane, PlacementSurfaceMap
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_mapping.snapshot import MapVolume


def fixture(z):
    seed = z == .76
    state = np.where(np.isnan(z), 'unknown', np.where(z == 0, 'free', 'occupied'))
    source = SimpleNamespace(observed_revision=1)
    plane = PlacementPlane(7, (0., 0., 1.), -.76, seed.sum(), .04, .76,
                           ((.76, seed.sum()),), 0., 0., 0., 0., seed, ())
    surface = PlacementSurfaceMap(source, (0., 0.), 0., 1., .01, state, None,
                                  z, seed*7, None, (plane,))
    volume = MapVolume(source, .01, (0., 0., 0.), (20, 20, 100),
                       bytes(40000), (True,)*40000)
    return surface, volume


def grid(size=1):
    z = np.full((20, 20), .76)
    z[9:9+size, 9:9+size] = np.nan
    return z


@pytest.mark.parametrize('size,count', [(1, 1), (2, 4), (4, 16), (5, 0)])
def test_limit(size, count):
    result = estimate_plane(*fixture(grid(size)), 7)
    assert result.mask4.sum() == result.mask8.sum() == count
    assert np.count_nonzero(result.hole_id) == size**2
    assert not result.z_container_m.flags.writeable


@pytest.mark.parametrize('kind', ['edge', 'free', 'high', 'seam', 'inactive'])
def test_entire_hole_excluded(kind):
    z = grid(2)
    if kind == 'edge':
        z[:10, 9] = np.nan
    if kind == 'seam':
        z[:, 9] = np.nan
    if kind in ('free', 'high'):
        z[9, 9] = 0 if kind == 'free' else .90
    surface, volume = fixture(z)
    if kind == 'inactive':
        active = list(volume.active)
        active[76*400+189] = False
        volume = replace(volume, active=tuple(active))
    assert not estimate_plane(surface, volume, 7).mask4.any()


def test_diagonal_and_band():
    z = grid()
    np.fill_diagonal(z[:10, :10], np.nan)
    z[14, :4] = [.74, .75, .77, .78]
    result = estimate_plane(*fixture(z), 7)
    assert result.mask4[9, 9] and not result.mask8.any()
    assert result.band_mask[14, :4].tolist() == [False, True, True, False]


def test_version_and_fit():
    surface, volume = fixture(grid())
    with pytest.raises(ValueError, match='PLANE_VOLUME_MISMATCH'):
        estimate_plane(surface, replace(volume, source=SimpleNamespace(observed_revision=2)), 7)
    for normal in ((np.nan, 0., 1.), (np.sqrt(1-.89**2), 0., .89)):
        plane = replace(surface.planes[0], normal=normal)
        with pytest.raises(ValueError, match='INVALID_PLANE_FIT'):
            estimate_plane(replace(surface, planes=(plane,)), volume, 7)


@pytest.mark.parametrize('rotation', range(4))
@pytest.mark.parametrize('mirror', (True, False))
def test_axes(rotation, mirror):
    z = grid(2)
    z[5, 8] = np.nan
    result = estimate_plane(*fixture(np.rot90(z.T if mirror else z, rotation)), 7)
    for value in (result.mask4, result.mask8, result.z_container_m):
        restored = np.rot90(value, -rotation)
        expected = np.isnan(z) if value.dtype == bool else np.where(np.isnan(z), .76, np.nan)
        np.testing.assert_array_equal(restored.T if mirror else restored, expected)
