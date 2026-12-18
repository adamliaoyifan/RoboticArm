"""Analytic first returns and independent perturbations for precision scans."""
import numpy as np
import pytest

from research.packing_newton.sensors.live_bvh import build, cast


def wall(x, y=0., width=1.):
    vertices = np.array([[x,y,-1.],[x,y+width,-1.],[x,y+width,1.],[x,y,1.]])
    return vertices[[[0,1,2],[0,2,3]]]


@pytest.mark.parametrize("reverse", [False, True])
def test_edges_thin_wall_blind_zone_long_range(reverse):
    x = 1.55500002
    y = 2.00000002
    faces = np.concatenate([wall(x,y),wall(x+1e-7,y),wall(.05,5.),wall(39.999,-10.,20.)])
    if reverse:
        faces = faces[::-1,::-1].copy()
    # On and just outside a rim, on a shared diagonal, blind occluder and miss.
    ys = [y, y-1e-9, y+.5, 5.5, 12.]
    rays = np.array([[0.,v,0.,1.,0.,0.] for v in ys])
    hit = cast(build(faces),rays)
    np.testing.assert_allclose(hit, [x,39.999,x,.05,np.inf], atol=1e-13, rtol=0)
    assert np.rint(hit[0]/.01) == 156
    assert np.rint(cast(build(wall(1.55499998)),rays[:1]*[1,0,1,1,1,1])[0]/.01) == 155


def test_grazing_motion_against_analytic_plane():
    rng = np.random.default_rng(20261217)
    n = 601
    slopes = rng.uniform(1e-8,1e-5,n)
    rays = np.zeros((n,6))
    rays[:,0] = 4.-slopes*20.
    rays[:,1] = rng.uniform(-.1,.1,n)
    rays[:,3] = slopes
    rays[:,4] = np.sqrt(1-slopes**2)
    hit = cast(build(wall(4.,19.,2.)),rays)
    np.testing.assert_allclose(hit,(4.-rays[:,0])/rays[:,3],rtol=1e-14)


def test_independent_perturbations_and_reversed_clutter():
    rng = np.random.default_rng(20261218)
    n = 2001
    rays = rng.normal(size=(n,6))
    rays[:,0] = rng.uniform(-.01,.01,n)
    rays[:,3] = 1.
    rays[:,3:] /= np.linalg.norm(rays[:,3:],axis=1)[:,None]
    expected = np.full(n,np.inf)
    faces = []
    for x,y in rng.uniform([.04,-12.],[40.,12.],(150,2)):
        faces.extend(wall(x,y))
        distance = (x-rays[:,0])/rays[:,3]
        endpoints = rays[:,:3]+distance[:,None]*rays[:,3:]
        valid = (np.abs(endpoints[:,2])<=1)&(np.abs(endpoints[:,1]-y-.5)<=.5)
        expected[valid] = np.minimum(expected[valid],distance[valid])
    assert np.isfinite(expected).any() and np.isinf(expected).any()
    np.testing.assert_allclose(cast(build(np.array(faces)),rays),expected,atol=2e-13,rtol=0)


def test_projection_rounding_and_blind_first_hit():
    from research.packing_newton.sensors.live_motion import project
    unit = np.tile([1.,0.,0.], (7,1))
    depth = np.array([.05,.105-.00000001,.105+.00000001,1.55500002,40.,40.01,np.inf])
    xyz = project(unit,depth,.1,40.,.01)
    np.testing.assert_allclose(xyz[:,0],[np.inf,.10,.11,1.56,40.,np.inf,np.inf])


def test_nonfinite_geometry_rejected():
    with pytest.raises(ValueError, match="nonfinite"):
        build(wall(np.nan))
