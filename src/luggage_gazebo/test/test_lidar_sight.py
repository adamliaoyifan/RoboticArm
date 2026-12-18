"""Behavioral gates for the pure OCC sightline predictor."""

import numpy as np
import pytest

from luggage_sim_runtime.lidar_sight import visible_through_occ


class _Volume:
    """MapVolume-compatible fixture: x-fastest states, aligned active mask."""

    def __init__(self, resolution_m=0.05, origin_container=(0.0, 0.0, 0.0),
                 dimensions_xyz=(6, 5, 4), occupied=(), inactive_occupied=(),
                 unknown=()):
        self.resolution_m = resolution_m
        self.origin_container = tuple(origin_container)
        self.dimensions_xyz = tuple(dimensions_xyz)
        count = int(np.prod(self.dimensions_xyz))
        states = np.ones(count, dtype=np.uint8)
        active = np.ones(count, dtype=np.uint8)
        for key in occupied:
            states[np.ravel_multi_index(key, self.dimensions_xyz, order='F')] = 2
        for key in unknown:
            flat = np.ravel_multi_index(key, self.dimensions_xyz, order='F')
            states[flat] = 0
            active[flat] = 0
        for key in inactive_occupied:
            flat = np.ravel_multi_index(key, self.dimensions_xyz, order='F')
            states[flat] = 2
            active[flat] = 0
        self.states = states.tobytes()
        self.active = tuple(int(v) for v in active)

    def center(self, key):
        return tuple(self.origin_container[axis] + (k + 0.5) * self.resolution_m
                     for axis, k in enumerate(key))


def wall_keys(x, dims=(6, 5, 4)):
    return [(x, y, z) for y in range(dims[1]) for z in range(dims[2])]


def test_empty_grid_sees_every_target():
    vol = _Volume()
    keys = np.array([(0, 0, 0), (5, 4, 3), (3, 2, 2), (5, 0, 0), (1, 2, 1)])
    mask = visible_through_occ(vol, vol.center((1, 2, 1)), keys)
    assert mask.shape == (len(keys),) and mask.dtype == np.bool_
    assert mask.all()


def test_wall_blocks_and_gap_admits():
    vol = _Volume(occupied=wall_keys(3))
    eye = vol.center((1, 2, 1))
    mask = visible_through_occ(vol, eye, np.array([(5, 2, 1), (2, 2, 1), (3, 2, 1)]))
    assert mask.tolist() == [False, True, True]
    gap = [k for k in wall_keys(3) if k != (3, 2, 1)]
    assert visible_through_occ(
        _Volume(occupied=gap), eye, np.array([(5, 2, 1)])).all()


def test_unknown_and_inactive_cells_never_block():
    vol = _Volume()
    eye = vol.center((1, 2, 1))
    keys = np.array([(5, 2, 1)])
    assert visible_through_occ(
        _Volume(unknown=wall_keys(3)), eye, keys).all()
    assert visible_through_occ(
        _Volume(inactive_occupied=[(3, 2, 1)]), eye, keys).all()


def test_target_cell_occupied_and_zero_length_sightline():
    vol = _Volume(occupied=[(3, 2, 1), (4, 2, 2)])
    eye = vol.center((1, 2, 1))
    # The wall cell in front of the target blocks; the target cell never does.
    assert not visible_through_occ(vol, eye, np.array([(4, 2, 1)])).any()
    assert visible_through_occ(vol, eye, np.array([(3, 2, 1)])).all()
    inside = vol.center((4, 2, 2))
    assert visible_through_occ(vol, inside, np.array([(4, 2, 2)])).all()


def test_occupied_eye_cell_blocks_every_sightline():
    vol = _Volume(occupied=[(2, 2, 1)])
    eye = vol.center((2, 2, 1))
    keys = np.array([(4, 2, 1), (0, 2, 1)])
    assert not visible_through_occ(vol, eye, keys).any()
    free_eye = vol.center((1, 2, 1))
    assert visible_through_occ(
        vol, free_eye, np.array([(0, 2, 1), (2, 3, 1)])).all()
    assert not visible_through_occ(vol, free_eye, np.array([(4, 2, 1)])).any()


@pytest.mark.parametrize('resolution', [0.02, 0.05])
@pytest.mark.parametrize('origin', [(0.0, 0.0, 0.0), (0.3, -0.2, 1.1)])
def test_axis_origins_and_resolution_are_honored(resolution, origin):
    vol = _Volume(resolution_m=resolution, origin_container=origin,
                  dimensions_xyz=(7, 5, 4), occupied=wall_keys(4, (7, 5, 4)))
    eye = vol.center((0, 2, 1))
    keys = np.array([(6, 2, 1), (3, 2, 1), (4, 2, 1)])
    mask = visible_through_occ(vol, eye, keys)
    assert mask.tolist() == [False, True, True]


def test_x_fastest_flat_layout_is_not_transposed():
    dims = (4, 4, 4)
    assert np.ravel_multi_index((2, 1, 3), dims, order='F') == 54
    assert np.ravel_multi_index((2, 3, 1), dims, order='F') == 30
    vol = _Volume(dimensions_xyz=dims, occupied=[(2, 1, 3)])
    assert not visible_through_occ(
        vol, vol.center((0, 1, 3)), np.array([(3, 1, 3)])).any()
    assert visible_through_occ(
        vol, vol.center((0, 3, 1)), np.array([(3, 3, 1)])).all()


def test_corner_tie_advances_both_axes_without_edge_neighbors():
    eye = _Volume(dimensions_xyz=(5, 5, 4)).center((0, 0, 1))
    keys = np.array([(3, 3, 1)])
    # Amanatides-Woo steps tied axes together, so the ray visits (1,1,1) at
    # the shared corner and never the two edge-adjacent cells.
    assert visible_through_occ(
        _Volume(dimensions_xyz=(5, 5, 4), occupied=[(1, 0, 1), (0, 1, 1)]),
        eye, keys).all()
    assert not visible_through_occ(
        _Volume(dimensions_xyz=(5, 5, 4), occupied=[(1, 1, 1)]),
        eye, keys).any()


def test_rays_are_clipped_to_the_volume_interior():
    wall = wall_keys(3)
    vol = _Volume(occupied=wall)
    empty = _Volume()
    eye_out = (-0.1, 0.125, 0.075)
    # Outside eye, outside target: crossing the interior is blocked by the
    # wall; an empty interior stays visible.
    outside_key = np.array([(8, 2, 1)])
    assert visible_through_occ(empty, eye_out, outside_key).all()
    assert not visible_through_occ(vol, eye_out, outside_key).any()
    # Segment entirely before the x=0 face never enters and cannot block.
    assert visible_through_occ(
        vol, (-0.2, 0.125, 0.075), np.array([(-2, 2, 1)])).all()
    # Outside eye, inside target across the wall.
    assert not visible_through_occ(vol, eye_out, np.array([(5, 2, 1)])).any()


def test_batched_eyes_match_per_eye_calls():
    vol = _Volume(occupied=wall_keys(3) + [(2, 2, 1)])
    keys = np.array([(5, 2, 1), (2, 2, 1), (0, 4, 3)])
    eyes = np.array([
        vol.center((1, 2, 1)),
        vol.center((2, 2, 1)),
        (-0.1, 0.125, 0.075),
    ])
    batched = visible_through_occ(vol, eyes, keys)
    assert batched.shape == (3, 3)
    for row, eye in enumerate(eyes):
        assert batched[row].tolist() == visible_through_occ(vol, eye, keys).tolist()


def _sample_blocked(vol, eye, key, samples=400):
    """Independent dense-sampling oracle for one generic (perturbed) ray."""
    origin = np.array(vol.origin_container)
    dims = np.array(vol.dimensions_xyz)
    seg = np.asarray(vol.center(key)) - np.asarray(eye)
    states = np.frombuffer(vol.states, np.uint8)
    active = np.asarray(vol.active, np.uint8)
    for t in np.linspace(0.0, 1.0, samples + 2)[1:-1]:
        idx = np.floor((np.asarray(eye) + t * seg - origin) / vol.resolution_m)
        idx = idx.astype(np.int64)
        if np.any(idx < 0) or np.any(idx >= dims) or np.array_equal(idx, key):
            continue
        flat = idx[0] + dims[0] * (idx[1] + dims[1] * idx[2])
        if states[flat] == 2 and active[flat]:
            return True
    return False


def test_forty_five_views_over_1200_targets_stay_bounded_and_consistent():
    rng = np.random.default_rng(7)
    dims = (30, 20, 10)
    vol = _Volume(dimensions_xyz=dims, occupied=wall_keys(15, dims))
    keys = rng.integers(0, dims, size=(1200, 3))
    eyes = []
    for x in [2] * 22 + [28] * 23:
        eyes.append(vol.center((x, rng.integers(0, 20), rng.integers(0, 10))))
    eyes = np.array(eyes)

    mask = visible_through_occ(vol, eyes, keys)
    assert mask.shape == (45, 1200)

    west = np.array([eye[0] < 15 * 0.05 for eye in eyes])
    east = ~west
    behind_wall_west = keys[:, 0] >= 16
    behind_wall_east = keys[:, 0] <= 14
    on_wall = keys[:, 0] == 15
    assert not mask[np.ix_(west, behind_wall_west)].any()
    assert not mask[np.ix_(east, behind_wall_east)].any()
    # A grazing ray can pass through another wall cell before reaching its target.
    assert mask[:, on_wall].any() and not mask[:, on_wall].all()

    jitter = np.array([0.0007, -0.0013, 0.0009]) * 0.05
    for pair in rng.integers(0, (45, 1200), size=(24, 2)):
        view, target = int(pair[0]), int(pair[1])
        eye = tuple(np.asarray(eyes[view]) + jitter)
        assert bool(mask[view, target]) == bool(
            visible_through_occ(vol, eye, keys[target:target + 1])[0])
        assert bool(mask[view, target]) == (
            not _sample_blocked(vol, eye, keys[target]))


def test_invalid_inputs_are_refused():
    vol = _Volume()
    with pytest.raises(ValueError):
        visible_through_occ(vol, (np.nan, 0.0, 0.0), np.array([(1, 2, 1)]))
    with pytest.raises(ValueError):
        visible_through_occ(vol, vol.center((1, 2, 1)), np.array([(1.5, 2, 1)]))
    bad_states = _Volume()
    object.__setattr__(bad_states, 'states', b'\x01')
    with pytest.raises(ValueError):
        visible_through_occ(bad_states, vol.center((1, 2, 1)),
                            np.array([(1, 2, 1)]))
    bad_res = _Volume()
    bad_res.resolution_m = 0.0
    with pytest.raises(ValueError):
        visible_through_occ(bad_res, vol.center((1, 2, 1)),
                            np.array([(1, 2, 1)]))
