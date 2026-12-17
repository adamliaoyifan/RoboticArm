"""Synthetic geometry only. No claim about deployed identity availability."""
import math

import pytest

from luggage_perception.static_top_filter import StaticTopFilter, TopSample


def sample(ms, x=0., yaw=0., tilt=0., **changes):
    angle = math.radians(tilt)
    args = dict(session="run", generation=1, instance_id="a", frame_id="world",
                stamp_ns=ms * 1_000_000, center_m=(x, 0., 1.),
                normal=(math.sin(angle), 0., math.cos(angle)),
                yaw_rad=None if yaw is None else math.radians(yaw))
    args.update(changes)
    return TopSample(**args)


def test_axial_wrap_and_near_square():
    f = StaticTopFilter()
    f.update(sample(1, yaw=179))
    assert f.update(sample(2, yaw=1)).top.yaw_rad == pytest.approx(0)
    assert f.update(sample(3, yaw=None)).top.yaw_rad is None
    f.update(None)
    f.update(sample(4, yaw=90))
    assert f.update(sample(5, yaw=0)).top.yaw_rad is None


def test_boundary_and_rolling_window():
    f = StaticTopFilter()
    f.update(sample(1))
    f.update(sample(251, .005, tilt=1))
    result = f.update(sample(501, .003, tilt=.5))
    assert result.sample_count == 3
    assert result.top.center_m == (.003, 0., 1.)
    assert result.top.normal[0] == pytest.approx(math.sin(math.radians(.5)))
    result = f.update(sample(751, .004))
    assert (result.first_stamp_ns, result.last_stamp_ns) == (251000000, 751000000)
    assert result.top.center_m[0] == .004
    assert f.update(sample(1002)).sample_count == 1


@pytest.mark.parametrize("changes", [
    {"generation": 2}, {"session": "new"}, {"frame_id": "other"},
    {"instance_id": "b"}, {"tilt": 1.01}, {"x": .00501},
])
def test_switch(changes):
    f = StaticTopFilter()
    f.update(sample(1))
    assert f.update(sample(2, **changes)).sample_count == 1


@pytest.mark.parametrize("changes", [
    {"valid": False}, {"instance_id": ""}, {"generation": 0},
    {"normal": (0, 0, 0)}, {"normal": (1, 0, 0)}, {"normal": (0, 0, -1)},
    {"normal": (0, 0, math.inf)}, {"x": math.nan}, {"yaw": math.nan},
])
def test_invalid_clears(changes):
    f = StaticTopFilter()
    f.update(sample(1))
    assert f.update(sample(2, **changes)) is None
    assert f.update(sample(3)).sample_count == 1


def test_disappearance_duplicate_and_rollback():
    f = StaticTopFilter()
    f.update(sample(9))
    assert f.update(sample(9, .05)) is None
    assert f.update(sample(8)) is None
    assert f.update(sample(10)).sample_count == 2
    assert f.update(None) is None
    assert f.update(sample(10)) is None
    assert f.update(sample(11)).sample_count == 1
    assert f.update(sample(1, session="restart")).sample_count == 1


def test_twenty_teleports():
    f = StaticTopFilter()
    for i in range(21):
        x = (i % 2) * .05
        for j in range(3):
            result = f.update(sample(1 + (3*i + j)*100, x))
            assert result.sample_count == j + 1
            assert result.top.center_m == (x, 0., 1.)
