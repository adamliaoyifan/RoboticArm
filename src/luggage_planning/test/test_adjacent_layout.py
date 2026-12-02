"""Finite certified comparison and doorway heuristics; no safety relaxation."""
import numpy as np
from luggage_planning.joint_operation.certified_layout import CertifiedLayoutSelection
from luggage_planning.joint_operation.remaining_space import remaining_space_quality, aperture_columns
from luggage_planning.joint_operation.aperture_geometry import ApertureGeometry


def offer(owner, name, region, quality, *, upper=False, height=0, gap=1):
    return owner.retain((upper, height, region, quality, gap, 100, name), name)[1]


def test_adjacent_quality_can_win_but_cannot_chain_towards_door():
    owner = CertifiedLayoutSelection()
    assert offer(owner, 'deep', 0, -10) == 'deep'
    assert offer(owner, 'adjacent', 1, -20) == 'adjacent'
    assert offer(owner, 'door', 2, -100) == 'adjacent'
    assert offer(owner, 'stack', 0, -1000, upper=True, height=.2) == 'adjacent'


def test_deeper_certified_anchor_moves_window_preserving_region_winners():
    owner = CertifiedLayoutSelection()
    assert offer(owner, 'r3', 3, -100) == 'r3'
    assert offer(owner, 'r2', 2, -20) == 'r3'
    assert offer(owner, 'r1', 1, -10) == 'r2'
    assert offer(owner, 'r0', 0, -1) == 'r1'


def test_space_quality_before_gap_and_support_height_before_quality():
    owner = CertifiedLayoutSelection()
    assert offer(owner, 'close', 0, -5, gap=.01) == 'close'
    assert offer(owner, 'usable', 1, -10, gap=.1) == 'usable'
    assert offer(owner, 'higher', 0, -100, height=.02) == 'usable'


def test_actual_aperture_does_not_seed_closed_wall_or_isolated_pocket():
    aperture = ApertureGeometry([[-.5, y, z] for y in (-.1, .1) for z in (.53, 1.5)], [1, 0, 0])
    columns = aperture_columns(aperture, (-.5, -.4), .1, 8)
    assert np.flatnonzero(columns).tolist() == [3, 4]
    free = np.ones((6, 8), dtype=bool)
    assert remaining_space_quality(free, columns) == (48, 48)
    free[1, :] = False
    assert remaining_space_quality(free, columns) == (8, 8)
    free[0, 3:5] = False
    assert remaining_space_quality(free, columns) == (0, 0)
