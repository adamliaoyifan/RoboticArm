"""Checks for the offline height projection on native [z, y, x] grids."""

import numpy as np
import pytest

from interval import project


def test_prescan_edges_and_xy_order():
    states = np.ones((99, 2, 3), dtype=np.uint8)
    states[75, 0, 0] = 0
    states[76, 0, 1] = 0
    states[77, 0, 2] = 0
    states[97, 1, 0] = 0
    states[98, 1, 1] = 0
    states.setflags(write=False)

    masks = project(states, 77, 98)
    for name, mask in vars(masks).items():
        assert mask.shape == (2, 3)
        assert mask.dtype == (np.int32 if name == 'clear_from' else np.bool_)
    np.testing.assert_array_equal(masks.unknown, [[1, 1, 1], [1, 1, 0]])
    np.testing.assert_array_equal(masks.noncontact, [[1, 0, 0], [0, 1, 0]])
    np.testing.assert_array_equal(masks.unresolved, [[0, 1, 1], [1, 0, 0]])
    np.testing.assert_array_equal(masks.body_unknown, [[0, 0, 1], [1, 0, 0]])
    np.testing.assert_array_equal(masks.contact_unknown, [[0, 1, 0], [0, 0, 0]])
    assert not masks.body_blocked.any()
    assert not masks.contact.any()


def test_contact_requires_highest_occupied_voxel_even_above_stop():
    states = np.array([
        [2, 0, 0, 2, 2],
        [2, 2, 2, 0, 1],  # contact layer
        [1, 2, 1, 0, 1],  # body
        [0, 1, 2, 1, 1],
    ], dtype=np.uint8)[:, None, :]

    masks = project(states, 2, 3)
    np.testing.assert_array_equal(masks.contact, [[1, 0, 0, 0, 0]])
    np.testing.assert_array_equal(masks.contact_unknown, [[0, 0, 0, 1, 0]])
    np.testing.assert_array_equal(masks.body_blocked, [[0, 1, 0, 0, 0]])
    np.testing.assert_array_equal(masks.body_unknown, [[0, 0, 0, 1, 0]])
    assert not masks.unknown.any()
    assert not masks.noncontact.any()
    assert not masks.unresolved.any()


def test_inactive_never_proves_free_or_contact():
    states = np.array([
        [3, 3, 1, 1],
        [3, 0, 3, 1],
        [3, 1, 0, 0],
    ], dtype=np.uint8)[:, None, :]

    masks = project(states, np.uint64(1), np.int32(3))
    np.testing.assert_array_equal(masks.unknown, [[0, 1, 1, 1]])
    np.testing.assert_array_equal(masks.unresolved, [[0, 1, 1, 1]])
    np.testing.assert_array_equal(masks.body_blocked, [[1, 0, 1, 0]])
    assert not masks.noncontact.any()
    assert not masks.contact_unknown.any()
    assert not masks.contact.any()


@pytest.mark.parametrize("bottom, stop", [
    (0, 2), (-1, 2), (1, 1), (2, 1), (1, 4), (True, 2), (1, 2.0),
])
def test_invalid_edges(bottom, stop):
    with pytest.raises(ValueError):
        project(np.ones((3, 1, 1), dtype=np.uint8), bottom, stop)


@pytest.mark.parametrize("states", [
    np.ones((2, 1), dtype=np.uint8),
    np.ones((2, 1, 0), dtype=np.uint8),
    np.ones((2, 1, 1), dtype=np.int8),
    np.ma.masked_all((2, 1, 1), dtype=np.uint8),
    np.array([1, 1, 4], dtype=np.uint8)[:, None, None],
])
def test_invalid_native_grid(states):
    with pytest.raises(ValueError):
        project(states, 1, 2)


def test_clearance_stops_at_first_nonfree_layer_and_ignores_above():
    grid = np.ones((6, 1, 5), dtype=np.uint8)
    grid[0, 0, 0] = 0
    grid[1, 0, 1] = 3
    grid[2, 0, 2] = 2
    grid[4, 0, 3] = 0
    grid[5, 0, 4] = 0
    masks = project(grid, 3, 5)
    np.testing.assert_array_equal(masks.clear_from, [[1, 2, 3, 5, 0]])
    np.testing.assert_array_equal(masks.noncontact, [[True, False, False, False, True]])


def test_a_deleted_obstacle_is_not_an_observation():
    original = np.array([0, 1, 2, 1], dtype=np.uint8)[:, None, None]
    diagnostic = original.copy()
    diagnostic[2] = 1
    masks = project(diagnostic, 2, 4, observed=original)
    assert masks.unknown.item() and masks.hypothetical_noncontact.item()
    assert masks.unresolved.item() and not masks.noncontact.item()
    assert masks.clear_from.item() == 3
    with pytest.raises(ValueError):
        project(diagnostic, 2, 4, observed=original[:3])
