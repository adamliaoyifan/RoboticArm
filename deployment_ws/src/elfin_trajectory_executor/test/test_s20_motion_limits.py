"""Offline S20 envelope, controller session and dispatch tests."""

import math
from pathlib import Path
import threading
import xml.etree.ElementTree as ET

import pytest

from elfin_trajectory_executor.huayan_interface import (
    HuayanInterface, RESULT_INVALID_GOAL, RESULT_SUCCESSFUL,
)
from elfin_trajectory_executor.sim_interface import SimInterface
from elfin_trajectory_executor.waypoint_profile import (
    JOINT_LIMITS_RAD, safe_waypoint_profile,
)
from .test_fake_cps_execute import _iface, _q, _traj


def test_authoritative_radians_both_backends():
    root = Path(__file__).resolve().parents[4]
    tree = ET.parse(root / "src/elfin_description/urdf/S20.urdf.xacro")
    bounds = tuple((float(row.get("lower")), float(row.get("upper")))
                   for row in tree.findall(".//joint/limit") if "lower" in row.attrib)
    assert bounds == JOINT_LIMITS_RAD
    iface, _, node = _iface()
    for backend in (iface, SimInterface(node)):
        for axis, limits in enumerate(bounds):
            for bound, direction in zip(limits, (-math.inf, math.inf)):
                traj = _traj([_q(0)], [0])
                traj.points[0].positions[axis] = bound
                assert backend.validate_trajectory(traj) is None
                traj.points[0].positions[axis] = math.nextafter(bound, direction)
                assert backend.validate_trajectory(traj)


@pytest.mark.parametrize("axis,degrees", [
    (0, 360.), (1, 10.), (1, 20.), (1, -191.), (2, 169.), (2, -169.),
    (3, 720.), (4, -360.), (5, 361.), (0, math.inf), (5, math.nan),
])
def test_invalid_last_knot_zero_cps_calls(axis, degrees):
    iface, cps, _ = _iface()
    last = _q(0.)
    last[axis] = degrees
    cps.calls.clear()
    assert iface.execute(_traj([_q(-5.), last], [0, 1]), None,
                         threading.Event()) == RESULT_INVALID_GOAL
    assert iface.execute_servo_j_path([_q(-5.), last], None,
                                      threading.Event()) == RESULT_INVALID_GOAL
    assert not cps.calls


@pytest.mark.parametrize("corrupt", [
    lambda t: t.points.clear(),
    lambda t: t.joint_names.reverse(),
    lambda t: t.joint_names.pop(),
    lambda t: t.joint_names.append(t.joint_names[0]),
    lambda t: t.points[-1].positions.pop(),
    lambda t: setattr(t.points[-1], "velocities", [math.nan] * 6),
    lambda t: setattr(t.points[-1], "accelerations", [math.inf] * 6),
    lambda t: setattr(t.points[-1], "effort", [0.]),
    lambda t: setattr(t.points[-1], "time_from_start", None),
    lambda t: setattr(t.points[-1].time_from_start, "sec", 0),
    lambda t: setattr(t.points[-1].time_from_start, "nanosec", 10**9),
])
def test_invalid_goal_before_connection_or_decimation(corrupt):
    iface, cps, _ = _iface()
    traj = _traj([_q(-5.), _q(-6.)], [0, 1])
    corrupt(traj)
    cps.calls.clear()
    assert iface.execute(traj, None, threading.Event()) == RESULT_INVALID_GOAL
    assert not cps.calls


@pytest.mark.parametrize("field,bad", [
    ("joint_max_acc", None), ("joint_max_acc", [1.] * 5 + [0.]),
    ("joint_max_vel", [math.nan] * 6), ("joint_max_vel", [10.] * 5),
    ("joint_range", []), ("joint_range", [0.] * 24),
])
def test_failed_limit_refresh_invalidates_old_session(field, bad):
    iface, cps, _ = _iface()
    assert iface.profile_digest
    setattr(cps, field, bad)
    assert not iface._read_controller_motion_limits()
    assert not iface.profile_digest
    cps.calls.clear()
    assert iface.execute(_traj([_q(-5.)], [0]), None, threading.Event()) == RESULT_INVALID_GOAL
    assert iface.execute_servo_j_path([_q(-5.)], None, threading.Event()) == RESULT_INVALID_GOAL
    assert not cps.calls


def test_controller_intersection_frozen_and_bound_to_digest():
    iface, cps, _ = _iface()
    original = iface.profile_digest
    cps.joint_range[7] = -30.
    cps.joint_max_acc[2] = 22.5
    assert iface.profile_digest == original
    assert iface._read_controller_motion_limits()
    assert iface.profile_digest != original
    assert iface.joint_limits_deg[1][0] == -30.
    assert iface.joint_limits_deg[1][1] == math.degrees(.1745)
    cps.calls.clear()
    assert iface.execute(_traj([_q(-1.), _q(-31.)], [0, 1]), None,
                         threading.Event()) == RESULT_INVALID_GOAL
    assert not cps.calls
    cps.joint_max_acc[2] = 500.
    assert iface.execute(_traj([_q(-10.), _q(-20.)], [0, .5]), lambda _: None,
                         threading.Event()) == RESULT_SUCCESSFUL
    assert [args[7:9] for args in cps.waypoint_args] == [(17., 18.)] * 2


def test_cps_rules_are_further_restricted_on_s20():
    assert safe_waypoint_profile(54, 60, 60, [120]*6, [80]*6) == (18, 20)
    assert safe_waypoint_profile(18, 18, 60, [120]*6, [80]*6) == (17, 18)
    assert HuayanInterface.JOINT_LIMITS_DEG[1][1] < 10.


def test_lower_requested_speed_is_not_raised_to_the_fallback():
    iface, cps, _ = _iface()
    traj = _traj([_q(-5.)], [1])
    traj.points[0].velocities = [math.radians(4.)] * 6
    assert iface.execute(traj, lambda _: None, threading.Event()) == RESULT_SUCCESSFUL
    assert cps.waypoint_args[0][7:9] == (4., 20.)
