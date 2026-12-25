"""Use a separate Slerp and the full state replay as numerical controls."""
import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation, Slerp

from research.packing_newton.sensors.live_motion import forward, inverse, segments


@pytest.mark.parametrize("angle", [0., 1e-12, .001, 1.3, np.pi-1e-12, np.pi])
def test_interval_rotation(angle):
    start = Rotation.from_rotvec([.3, -.4, .8])
    end = start * Rotation.from_rotvec(np.array([1., 2., -3.])*angle/np.sqrt(14))
    endpoints = Rotation.concatenate([start, end])
    poses = np.tile(np.eye(4), (1, 2, 1, 1))
    poses[0, :, :3, :3] = endpoints.as_matrix()
    p, = segments(poses)
    oracle = Slerp([0, 1], Rotation.from_matrix(poses[0, :, :3, :3]))
    ray = np.array([.4, -.7, 1.8])
    for t in [0., .001, .5, .97, 1.]:
        expected = oracle(t).apply(ray)
        np.testing.assert_allclose(forward(p, *ray, t), expected, atol=3e-15, rtol=0.)
        recovered = inverse(p, *expected, math.sin(t*p[12]), math.cos(t*p[12]))
        np.testing.assert_allclose(recovered, ray, atol=4e-15, rtol=0.)


def _slab(origin, direction, half):
    """Two-sided analytic box. Origins are outside the box in this fixture."""
    with np.errstate(divide="ignore"):
        a = (-half-origin)/direction
        b = (half-origin)/direction
    entry = np.minimum(a, b).max(axis=1)
    leave = np.maximum(a, b).min(axis=1)
    return np.where((entry > 0) & (entry <= leave), entry, np.inf)


@pytest.mark.parametrize("ms", [5, 10])
@pytest.mark.parametrize("precision", [False, True])
def test_rotating_held_box_against_independent_slabs(ms, precision):
    import trimesh
    from research.packing_newton.sensors.live_scene import LiveScene, _Part

    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .01
    half = np.array([.12, .20, .13])
    mount = np.array([.65, .2, 0.])
    scene._carryon_parts = [1]
    box = trimesh.creation.box(2*half).apply_translation(mount)
    wall = trimesh.creation.box([.1, 8., 8.]).apply_translation([3.05, 0., 0.])
    part = _Part
    if precision:
        from research.packing_newton.sensors.live_bvh import DoublePart
        part = DoublePart
        scene.precision = True
        scene.endpoint_fk = lambda state: state  # analytic poses already in the base frame
    scene._parts = [part("wall", wall, [0]*3),
                    part("held", box, [0]*3, lambda s: s["tool"])]
    # Fixed grasp. The payload centre moves on an arc about the wrist.
    # Beam times are deliberately interleaved, including the left endpoint.
    f = np.random.default_rng(360).permutation(1000)/1000
    beams = np.column_stack((np.ones(len(f)), .8*(f-.5), .03*np.sin(f)))
    beams /= np.linalg.norm(beams, axis=1)[:, None]
    states = []
    for t in range(0, 101, ms):
        tool, sensor = np.eye(4), np.eye(4)
        tool[:3,:3] = Rotation.from_euler("z", t*.015-.9).as_matrix()
        tool[:3,3] = [1., .001*t, 0.]
        sensor[:3,:3] = Rotation.from_euler("y", .0003*t).as_matrix()
        sensor[:3,3] = [.0001*t, -.0002*t, .00015*t]
        states.append(dict(tool=tool, base_fk={"livox_frame": sensor}))
    intercepted = 0
    for a,b in zip(states, states[1:]):
        def sample(x, y):
            r = Slerp([0., 1.], Rotation.from_matrix([x[:3,:3], y[:3,:3]]))(f)
            return r, x[:3,3] + f[:,None]*(y[:3,3]-x[:3,3])
        wrist, centre = sample(a["tool"], b["tool"])
        lidar, origin = sample(a["base_fk"]["livox_frame"], b["base_fk"]["livox_frame"])
        direction = lidar.apply(beams)
        front = _slab(wrist.inv().apply(origin-centre)-mount, wrist.inv().apply(direction), half)
        back = (3.-origin[:,0])/direction[:,0]
        intercepted += np.count_nonzero(front<back)
        expected = np.minimum(front, back)
        hits = scene.scan_motion([a,b], beams, f)
        measured = np.linalg.norm(hits, axis=1)
        # Exact first surface up to half a range bin and float32 projection.
        np.testing.assert_allclose(measured, expected, atol=.005001, rtol=0)
        assert not np.any((front<back) & (measured>=back-.01))
    assert 0 < intercepted < len(f)*(len(states)-1)


def test_interval_excludes_future_cargo_and_rejects_skips():
    import trimesh
    from research.packing_newton.sensors.live_scene import LiveScene, _Part

    scene = LiveScene.__new__(LiveScene)
    scene.base = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .01
    scene._carryon_parts = [0, 1, 2]
    scene._parts = [_Part(str(x), trimesh.creation.box([.1]*3).apply_translation([x,0.,0.]),
                         [0]*3) for x in (2.05, 1.05, .55)]
    states = [dict(arrival=dict(generation=g), bodies=[[],[],[]],
                   base_fk={"livox_frame":np.eye(4)}) for g in (1,3,5)]
    args = ([[1.,0.,0.]], [.999999])
    assert scene.scan_motion(states[:2], *args)[0,0] == 2.
    assert scene.scan_motion(states[1:], *args)[0,0] == 1.
    with pytest.raises(ValueError, match="staged motion"):
        scene.scan_motion(states[::2], *args)


@pytest.mark.parametrize("precision", [False, True])
def test_dynamic_roster_changes_only_at_measured_arrival(precision):
    from functools import partial
    import trimesh
    from research.packing_newton.sensors.live_scene import LiveScene, _Part
    from research.packing_newton.sensors.live_bvh import DoublePart

    scene = LiveScene.__new__(LiveScene)
    scene.dynamic = True
    scene.precision = precision
    scene.endpoint_fk = lambda state: state
    scene.base = scene.container = np.eye(4)
    scene.scan_range = (.1, 10.)
    scene.range_resolution = .001
    scene._carryon_parts = [0]
    part = DoublePart if precision else _Part
    mesh = trimesh.creation.box([.1]*3)
    scene._parts = [part("carryon-0", mesh, [0]*3, partial(scene._carryon_pose, 0))]
    bodies = [[x, 0., 0., 0., 0., 0., 1.] + [0.]*6 for x in (2.05, 1.05, .55)]
    states = [dict(arrival=dict(generation=g), bodies=bodies[:(g+1)//2],
                   base_fk={"livox_frame": np.eye(4)}) for g in (1, 3, 5, 5)]
    ray = [[1., 0., 0.]]
    for i, x in enumerate((2., 1., .5)):
        hits = scene.scan_motion(states[i:i+2], ray * 2, [0., .9999999])
        np.testing.assert_allclose(hits[:, 0], [x, x], atol=1e-6)
    assert len(scene._parts) == 3
    if precision:
        assert scene._parts[0].tree is scene._parts[2].tree
    else:
        assert scene._parts[0].scene is scene._parts[2].scene
        np.testing.assert_allclose(scene.scan_motion(
            states, ray * 4, [2., .99999, 1., 0.])[:, 0], [.5, 2., 1., 2.])
        for state, x in zip(states, (2., 1., .5, .5)):
            np.testing.assert_allclose(scene.scan(state, ray)[0, 0], x)
    for invalid in (states[::2], states[1::-1], [states[0], dict(states[1], bodies=bodies)],
                    [states[0], dict(states[1], bodies=bodies[:1])]):
        with pytest.raises(ValueError, match="staged motion"):
            scene.scan_motion(invalid, ray, [.5])
