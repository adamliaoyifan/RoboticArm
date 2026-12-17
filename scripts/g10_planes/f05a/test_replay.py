import numpy as np
from replay import ranking, free_windows, coverage
from luggage_mapping.plane_hypothesis import estimate_plane
from test_plane_hypothesis import fixture
from luggage_packing.horizontal_contact_support import HorizontalContactSupport


def test_ties_and_empty_selection():
    ids = np.array(["z", "a"])
    score = np.array([0.6, 0.59999999999])
    assert ranking(ids, score, np.ones(2, bool)).tolist() == [1, 0]
    assert not ranking(ids, score, np.zeros(2, bool)).size


def test_body():
    windows = np.array([[0, 0, 1, 3, 3], [0, 0, 2, 3, 3]])
    forbidden = np.zeros((3, 3, 3), bool)
    assert free_windows(forbidden, windows, 2).tolist() == [True, False]
    forbidden[1, 1, 1] = True
    assert not free_windows(forbidden, windows, 2).any()


def test_platform():
    z = np.full((20, 20), 0.76)
    for kind, reason in [
        ("flat", None),
        ("hole", "unknown_above_floor"),
        ("open", "unknown_above_floor"),
        ("high", "edge_occupied_overlap"),
    ]:
        if kind == "hole":
            z[9, 9] = np.nan
        if kind == "open":
            z[:, 9] = np.nan
        if kind == "high":
            z[9, 9] = 0.78
        surface, volume = fixture(z)
        native = HorizontalContactSupport(
            dict(
                resolution=0.01,
                nx=20,
                ny=20,
                height=z.T,
                state=surface.state.T,
                origin_local=(0, 0),
            )
        )
        plane = estimate_plane(surface, volume, 7)
        scores = coverage(surface, [plane], (0.1, 0.1, 0.1), np.array([[5, 5, 76, 10, 10]]))
        assert bool(scores["p7_ring4"][0] > scores["p7_band"][0]) == (kind == "hole")
        assert native.evaluate((0.1, 0.1), (0.1, 0.1), 0.76, 0.6)["reason"] == reason
        assert native.evaluate((0.01, 0.01), (0.1, 0.1), 0.76, 0.6)["reason"] == "outside_hull"
