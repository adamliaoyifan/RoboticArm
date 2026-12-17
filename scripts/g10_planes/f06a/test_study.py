"""Behaviour at the study boundary, independent of any historical expected winner."""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest

from luggage_planning.placement_prior.plane_study import (
    Proposal, _windows, rank, select_plane, study_plane,
)
from luggage_planning.placement_prior.plane_windows import (
    Window, coverage_grid, hull_margin, lifted_clearance, obstruction,
)


@pytest.mark.parametrize('width,passed', [(4999, False), (5000, True), (5001, True)])
def test_half_threshold(width, passed):
    mask = np.arange(10000)[None, :] < width
    env = SimpleNamespace(resolution_m=.01, origin_xyz=(0., 0., 0.))
    rows = list(_windows(env, mask, mask, mask, (100., .01, .2), 0., None))
    assert bool(rows) == passed
    if rows:
        assert rows[0][1]['coverage'] == pytest.approx(width / 10000)


def test_fractional_edge_area_and_measured_center():
    # 2.4 x 1.6 cells in a 3 x 2 window. Only 0.7 of the first column is covered.
    measured = np.array([[True, False, False]] * 2)
    assert coverage_grid(measured, 2.4, 1.6)[0, 0] == pytest.approx(.7 / 2.4)
    inferred = np.array([[False, True, False]] * 2)
    assert coverage_grid(measured | inferred, 2.4, 1.6)[0, 0] > .5
    assert hull_margin(measured | inferred, 2.4, 1.6, .01) > 0
    assert hull_margin(measured, 2.4, 1.6, .01) < 0
    assert hull_margin(measured[:, :2], 2., 2., .01) == 0
    assert hull_margin(np.zeros((2, 3), bool), 3., 2., .01) is None
    assert hull_margin(np.ones((1, 2), bool), 2., 0., .01) is None


def test_deterministic_shortlist_preserves_opposite_headings():
    proposal = Proposal(Window(2, 1, 2, 3, 0, (0, 0, 0)), .6, .52, .1, .1, None, None)
    alternate = replace(proposal, window=replace(proposal.window, angle=90), margin_m=.01)
    earlier = replace(proposal, window=replace(proposal.window, x=1))
    items = [proposal, earlier, alternate]
    ordered, limited = rank(items, 2)
    assert ordered == (earlier, proposal, alternate)
    assert rank(reversed(items), 2) == (ordered, limited)
    assert [p.headings_deg for p in limited] == [(0, 180), (90, 270)]
    assert rank(items, 1)[1] == (earlier,)
    with pytest.raises(ValueError):
        rank(items, 0)


def test_no_selection_from_missing_plane_or_changed_source():
    surface = SimpleNamespace(plane_id=np.array([[0, 1], [2, 3]]), source='record')
    for invalid in (True, 0, -1, 4):
        with pytest.raises(ValueError):
            select_plane(surface, invalid)
    selected = select_plane(surface, 3)
    surface.plane_id[0, 0] = 3
    assert select_plane(surface, 3) != selected
    with pytest.raises(ValueError, match='SNAPSHOT'):
        study_plane(SimpleNamespace(volume=SimpleNamespace(resolution_m=.01)), selected,
                    (.47, .34, .2), padding_m=.01)


def test_vertical_sweep_and_single_padding(monkeypatch):
    # A positive hull cannot override an unknown voxel in the carried body.
    monkeypatch.setattr('luggage_planning.placement_prior.plane_windows.contains_oriented_box',
                        lambda *args: True)
    cells = np.ones((50, 8, 8), dtype=np.uint8)
    env = SimpleNamespace(resolution_m=.01, active=cells.astype(bool), states=cells,
                          blocked=cells == 0, closed=cells == 0)
    window = Window(3, 3, 2, 2, 0, (.04, .04, .1))

    def check():
        return lifted_clearance(env, None, window, (.02, .02, .2), 0, .01)

    cells[24, 3, 1] = 2
    env.blocked[24, 3, 1] = True
    assert check() == (None, None)
    cells[34, 3, 2] = 0
    env.blocked[34, 3, 2] = True
    assert check() == (None, 'unknown')
    cells[24, 3, 2] = 2
    env.blocked[24, 3, 2] = True
    assert check() == ('occupied', 'occupied')
    env.active[24, 3, 2] = False
    assert obstruction(env, np.s_[24:25, 3, 2]) == 'inactive'
