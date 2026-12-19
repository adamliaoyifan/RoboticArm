import pytest
from score import compare, pose_error


def test_insufficient_or_invalid_timings():
    for rows in ([1] * 4, [1] * 6, [0] * 5, [float('nan')] * 5):
        with pytest.raises(AssertionError):
            compare([1] * 5, rows)


def test_median_budget():
    assert compare([10] * 5, [1, 11, 11, 12, 13])['passed']
    assert not compare([10] * 5, [1, 11, 11.01, 12, 13])['passed']


def test_quaternion_sign_and_rejection():
    p = dict(position_m=[0., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.])
    assert pose_error(p, dict(p, quaternion_xyzw=[0, 0, 0, -1])) == (0, 0)
    for bad in (dict(p, position_m=[0., 0., .01]), dict(p, quaternion_xyzw=[.1, 0, 0, 1])):
        with pytest.raises(AssertionError):
            pose_error(p, bad)
