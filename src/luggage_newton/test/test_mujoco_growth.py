"""Isolated CPU physics checks. No live worker, controller or ROS graph."""
from itertools import product

import numpy as np
import pytest

from luggage_newton.mujoco_world import World


RELEASE = [-2., 0., .125, 0., 0., .6, .8]


def _box(center, half):
    return np.array(list(product([-1., 1.], repeat=3))) * half + center


def _world(ms):
    pytest.importorskip("mujoco")
    cargo = _box([0., 0., 0.], [.275, .2, .125])
    deck = _box([-2., 0., -.1], [.5, .5, .1])
    floor = _box([0., 0., -.1], [1., 1., .1])
    info = dict(dt=ms / 1000., gravity_m_s2=-9.8, mass_kg=8., mu=.5,
                inertia_kg_m2=[.15, .25, .3], release=RELEASE, deck_index=1,
                until_saturation=True)
    return World(info, cargo, [deck, floor])


@pytest.mark.parametrize("ms", [5, 10])
def test_growth_preserves_every_integration_input_and_collision_id(ms):
    world = _world(ms)
    import mujoco as mj

    world.set_state(0, [0., 0., .125, 0., 0., .6, .8], [.01, .02, 0., 0., 0., -.02])
    world.step()
    assert world.floor_contacts[0] > 0
    for row in range(1, 73):
        model, data = world._model, world._data
        data.qfrc_applied[:] = np.arange(model.nv) / 8.
        data.xfrc_applied[:] = np.arange(model.nbody * 6).reshape(-1, 6) / 16.
        assert data.time > 0 and data.qacc_warmstart.any()
        before = [world.state(i) for i in range(row)]
        previous_floor = list(world.floor_contacts)
        previous_support = list(world.support_contacts)
        world.spawn()
        assert [world.state(i) for i in range(row)] == before
        assert world.state(row) == (RELEASE, [0.] * 6)
        assert world.floor_contacts == previous_floor + [0]
        assert world.support_contacts == previous_support + [0]
        assert world._model.nbody == model.nbody + 1
        for name in ("geom_bodyid", "geom_dataid", "geom_type", "geom_pos", "geom_quat",
                     "geom_contype", "geom_conaffinity", "geom_friction", "geom_solref"):
            np.testing.assert_array_equal(getattr(world._model, name)[:model.ngeom],
                                          getattr(model, name))
        np.testing.assert_array_equal(world._model.mesh_vert, model.mesh_vert)
        for bit in range(int(mj.mjtState.mjNSTATE)):
            flag = 1 << bit
            if not flag & int(mj.mjtState.mjSTATE_INTEGRATION):
                continue
            old = np.empty(mj.mj_stateSize(model, flag))
            new = np.empty(mj.mj_stateSize(world._model, flag))
            mj.mj_getState(model, data, old, flag)
            mj.mj_getState(world._model, world._data, new, flag)
            np.testing.assert_array_equal(new[:len(old)], old)
        assert not world._data.qacc_warmstart[-6:].any()
        world.set_state(row, [2. + row, 0., 1., 0., 0., 0., 1.], [0.] * 6)
        world.step(row)


def test_rigid_hold_cannot_impulse_a_released_body_and_release_restores_collisions():
    world, baseline = _world(10), _world(10)
    resting = [0., 0., .125, 0., 0., 0., 1.]
    for scene in (world, baseline):
        scene.set_state(0, resting, [.02, 0., 0., 0., 0., .03])
        scene.step()
    world.spawn()
    for _ in range(10):
        baseline.step()
        assert world.step(1, held=[resting, [0.] * 6]) == 0
        assert world.state(0) == baseline.state(0)
        assert world.floor_contacts == baseline.floor_contacts + [0]
        assert world.support_contacts == baseline.support_contacts + [0]
        assert world.support_pairs == []
        assert world._data.time == baseline._data.time
    above = [0., 0., .40, 0., 0., 0., 1.]
    world.step(1, held=[above, [.01, 0., 0., 0., 0., .2]])
    assert world.step(1) == 0
    assert world.support_contacts[1] == 0 and world.support_pairs == []
    assert world.state(1)[1] == pytest.approx([.01, 0., -.098, 0., 0., .2])
    for _ in range(100):
        contacts = world.step(1)
    assert contacts > 0 and world.floor_contacts[0] > 0 and world.floor_contacts[1] == 0
    assert world.support_pairs == [[0, 1, world.support_contacts[1]]]
    assert all(world.support_contacts)
    assert world.state(1)[0][2] == pytest.approx(.375, abs=.001)


def test_support_follows_the_normal_even_when_the_upper_body_arrived_first():
    world = _world(10)
    world.spawn()
    for i, z in enumerate((.40, .125)):
        world.set_state(i, [0., 0., z, 0., 0., 0., 1.], [0.] * 6)
    for _ in range(100):
        world.step(1)
    assert world.floor_contacts[0] == 0 and world.floor_contacts[1] > 0
    assert world.support_contacts[0] > 0
    assert world.support_pairs == [[1, 0, world.support_contacts[0]]]
    assert world.support_contacts[1] == world.floor_contacts[1]


def test_lateral_load_cannot_support_a_neighbor():
    world = _world(10)
    world.spawn()
    for i, x in enumerate((-.275, .275)):
        world.set_state(i, [x, 0., .125, 0., 0., 0., 1.], [0.] * 6)
    world._data.xfrc_applied[1:3, 0] = [80., -80.]
    for _ in range(100):
        contacts = world.step(1)
    assert contacts > world.floor_contacts[1] > 0
    assert world.support_contacts == world.floor_contacts
    assert world.support_pairs == []


def test_separating_contact_without_normal_load_does_not_count_as_support():
    world = _world(10)
    world.substeps = 1  # Observe the separating contact before the next collision query.
    world.set_state(0, [0., 0., .125 - 1.e-6, 0., 0., 0., 1.], [0., 0., .25, 0., 0., 0.])
    assert world.step() > 0 and world.floor_contacts[0] > 0
    assert world.support_contacts == [0] and world.support_pairs == []
