import numpy as np
import pytest

from luggage_surface_geometry import extract_grid, fit_plane, GridSettings
from luggage_surface_geometry.regions import contours


def test_metric_fit_mask_normal_orientation_and_signed_distances():
    xyz = np.array([[0,0,.3], [1,0,.5], [0,1,.2], [1,1,.4], [8,8,-9.], [np.nan,0,0]])
    original = xyz.copy()
    fit = fit_plane(xyz, valid=[True]*4+[False,True], reference_axis=[0,0,-1])
    np.testing.assert_allclose(fit.normal, np.array([.2,-.1,-1])/np.sqrt(1.05), atol=1e-12)
    np.testing.assert_allclose(fit.residual_m[:4], 0., atol=1e-12)
    assert np.isnan(fit.residual_m[4:]).all()
    assert fit.d_m == pytest.approx(.3/np.sqrt(1.05))
    np.testing.assert_equal(original, xyz)
    xyz[3,2] += .05
    a = fit_plane(xyz[:4])
    b = fit_plane(xyz[:4], reference_axis=[0,0,-1])
    np.testing.assert_allclose(a.residual_m, -b.residual_m)
    np.testing.assert_allclose(a.residual_m, xyz[:4]@a.normal+a.d_m, atol=1e-14)
    assert a.residual_m.min() < 0 < a.residual_m.max()


def test_invalid_and_degenerate_inputs():
    for points in (np.empty((0,3)), np.ones((3,3)), np.arange(24).reshape(8,3),
                   np.full((5,3), np.nan)):
        assert fit_plane(points) is None
    with pytest.raises(ValueError):
        fit_plane(np.ones((3,3)), reference_axis=[0,0,0])
    with pytest.raises(ValueError):
        fit_plane(np.ones((4,3)), valid=[True])
    assert contours(np.zeros((3,4), bool)) == []
    empty = np.empty((0,0))
    maps, planes = extract_grid(empty, empty, empty, cell_m=.01, origin_xy_m=(0.,0.))
    assert not planes and maps['labels'].shape == (0,0)


@pytest.mark.parametrize('cell', [.005,.01,.02])
def test_scale_origin_surface_ripple_and_holes(cell):
    y, x = np.indices((42,58))
    height = (50 + (x+y)%2)*cell
    height[18:22,22:26] = np.nan
    cfg = GridSettings(link_mm=cell*1000, max_local_rms_mm=cell*550)
    maps, patches = extract_grid(height,x,y,cfg,cell_m=cell,origin_xy_m=(1.2,-.7))
    assert len(patches) == 1
    assert patches[0]['peak_to_valley_mm'] == pytest.approx(cell*1000)
    assert any(row['parent'] >= 0 for row in contours(maps['labels']==1))
    valid = maps['labels'] > 0
    assert not valid[np.isnan(height)].any()
    a,b,c = patches[0]['abc_m']
    z = a*(1.2+(x+.5)*cell) + b*(-.7+(y+.5)*cell) + c
    np.testing.assert_allclose((height-z)[valid]*1000, maps['residual_mm'][valid], atol=1e-9)
