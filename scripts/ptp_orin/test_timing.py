from itertools import repeat

import pytest

from luggage_perception.site_timing import TimingWindow, pair_counts


@pytest.mark.parametrize("rate,expected_gap", [(50, False), (100, True)])
def test_sixty_ms_gap_depends_on_publisher_rate(rate, expected_gap):
    log = TimingWindow("joints", joint_hz=rate)
    for ms in (0, 10, 70):
        log.add(ms*10**6, ms*10**6, ms/1000)
    row = log.summary(.08)
    assert row["max_gap_ms"] == 60
    assert ("gap" in row["issues"]) == expected_gap


def test_executor_full_window():
    log = TimingWindow("joints", joint_hz=100)
    for tick in range(350):
        log.add(tick*10**7, tick*10**7, tick/100)
    assert log.summary(3.495)["n"] == 300


@pytest.mark.parametrize("rate", [None, 0, 60, 200])
def test_unknown_publisher_rate(rate):
    with pytest.raises(ValueError):
        TimingWindow("joints", joint_hz=rate)


def test_duplicate_images_are_not_one_pair():
    color, depth = TimingWindow("color"), TimingWindow("depth")
    for stamp in repeat(123, 2):
        color.add(stamp, stamp, 1.)
    depth.add(123, 123, 1.)
    assert pair_counts(color, depth, 2.) == dict(matched=1, unmatched=1)


def test_different_epochs_cannot_pair():
    color = TimingWindow("color", epoch=1)
    depth = TimingWindow("depth", epoch=2)
    color.add(123, 123, 1.)
    depth.add(123, 123, 1.)
    assert pair_counts(color, depth, 2.) == dict(matched=0, unmatched=2)


def test_rollback_survives_recovery_and_unrelated_window_is_clean():
    log = TimingWindow("imu")
    for ms in [100, 105, 90, *range(110, 4110, 5)]:
        log.add(ms*10**6, ms*10**6, ms/1000 if ms != 90 else .106)
    assert log.summary(4.11)["issues"] == []
    assert "non_increasing" in log.latched
    assert not TimingWindow("imu", epoch=1).latched
