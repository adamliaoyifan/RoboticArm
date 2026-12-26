"""Behavior at the S0 controller, release and observation boundaries."""

from dataclasses import replace
import json
from types import SimpleNamespace
import time
from unittest.mock import Mock

import pytest

from g10_planes.integration.support import feedback
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, JointKnot, OperationLeg


_STAMP = 123_000_000_000
_SECOND = 1_000_000_000
_HOLD = (0.0,) * 6


def _leg(name, phase, start, duration_ns):
    knots = tuple(JointKnot((start + offset,) * 6, (), (), (), t)
                  for offset, t in ((0, 0), (0.25, duration_ns // 4), (1, duration_ns)))
    return OperationLeg(name, phase, "req", "revision", _STAMP, OPERATION_JOINTS, knots)


_LEGS = (_leg("carry", "carry", 0, _SECOND),
         _leg("place_release", "carry", 1, 2 * _SECOND),
         _leg("place_retreat", "retreat", 2, 3 * _SECOND))


def _run(*, legs=_LEGS, q_hold=_HOLD, fault=None, **overrides):
    calls = Mock()
    calls.revalidate.return_value = True
    calls.release_world.return_value = None
    calls.observe.return_value = dict(accepted=True, overlap_rejected=True)
    for name, response in overrides.items():
        port = getattr(calls, name)
        if isinstance(response, BaseException) or callable(response):
            port.side_effect = response
        else:
            port.return_value = response
    result = feedback.replay(legs, q_hold, revalidate=calls.revalidate,
                             release_world=calls.release_world, observe=calls.observe,
                             deadline=time.monotonic() + 60, fault=fault)
    json.dumps(result, allow_nan=False)
    assert [e["event"] for e in result["events"]].count("terminal") == 1
    assert result["events"][-1]["event"] == "terminal"
    assert result["accepted"] == (result["state"] == "complete")
    assert result["may_have_payload"] == (result["confirmation_count"] == 0)
    return result, calls


@pytest.mark.parametrize("fault", [None, "duplicate_confirmation"])
def test_timed_knots_settle_at_both_barriers_and_revalidate_actual_joints(fault):
    result, calls = _run(fault=fault)
    assert result["accepted"]
    assert result["release_count"] == result["confirmation_count"] == result["retained_count"] == 1
    assert [name for name, _, _ in calls.mock_calls] == [
        "revalidate", "revalidate", "release_world", "revalidate", "observe"]
    assert [c.args for c in calls.revalidate.call_args_list] == [
        (i, leg, (float(i),) * 6) for i, leg in enumerate(_LEGS)]
    calls.release_world.assert_called_once_with((2.0,) * 6)
    calls.observe.assert_called_once_with(_STAMP + 3_500_000_000, _STAMP + 7 * _SECOND, (3.0,) * 6)
    assert result["actual_q"] == (3.0,) * 6
    assert result["virtual_ns"] == 7 * _SECOND
    assert result["observation"] == calls.observe.return_value
    events = result["events"]
    assert sum(e["event"] == "duplicate_confirmation_ignored" for e in events) == int(bool(fault))
    assert [e["stamp_ns"] - _STAMP for e in events if e["event"] == "feedback"] == [
        0, 250_000_000, _SECOND, _SECOND, 1_500_000_000, 3 * _SECOND,
        3_500_000_000, 4_250_000_000, 6_500_000_000]
    assert [e["samples"] for e in events if e["event"] == "settled"] == [51, 51]


@pytest.mark.parametrize("fault,reason,commands", [
    ("no_arrival", "no_arrival", 0),
    ("missing_confirmation", "missing_confirmation", 1),
    ("late_confirmation", "late_confirmation", 1),
])
def test_no_world_transition_or_retreat_without_confirmation(fault, reason, commands):
    result, calls = _run(fault=fault)
    assert result["reason"] == reason
    assert result["state"] == ("release_unconfirmed" if commands else "holding")
    assert result["release_count"] == commands
    assert result["confirmation_count"] == result["retained_count"] == 0
    assert result["release_ns"] is None and result["settled_ns"] is None
    assert result["virtual_ns"] <= 60 * _SECOND
    assert calls.revalidate.call_count == 2
    calls.release_world.assert_not_called()
    calls.observe.assert_not_called()


def test_blocked_retreat_leaves_retained_cargo_and_never_moves_empty_tool():
    result, calls = _run(revalidate=lambda i, leg, q: i != 2)
    assert result["state"] == "released_pending_verification"
    assert result["actual_q"] == (2.0,) * 6 and result["settled_ns"] is None
    assert result["retained_count"] == result["release_count"] == 1
    assert calls.revalidate.call_count == 3
    calls.observe.assert_not_called()


@pytest.mark.parametrize("mode,expected", [
    ("bias", "complete"), ("miss", "feedback_tracking_error"), ("oscillation", "settle_timeout")
])
def test_release_uses_measured_arrival_and_stability(monkeypatch, mode, expected):
    read = feedback._Controller.read_joints
    bias = 0.005

    def displaced(controller):
        nonlocal bias
        q = read(controller)
        if q[0] != 2.0:
            return q
        if mode == "oscillation":
            # Each sample stays inside endpoint tolerance, but movement exceeds
            # D2's 0.01 rad peak-to-peak displacement limit over the hold window.
            bias = -0.006 if bias > 0 else 0.006
        if mode == "miss":
            bias = 0.011
        return (q[0] + bias, *q[1:])

    monkeypatch.setattr(feedback._Controller, "read_joints", displaced)
    result, calls = _run()
    assert result["reason"] == expected
    if mode == "bias":
        actual = (2.005,) + (2.0,) * 5
        calls.release_world.assert_called_once_with(actual)
        calls.revalidate.assert_called_with(2, _LEGS[2], actual)
    else:
        assert result["release_count"] == 0
        calls.release_world.assert_not_called()


@pytest.mark.parametrize("index", [0, 1, 2])
@pytest.mark.parametrize("failure", [False, RuntimeError("native error")])
def test_revalidation_failure_stops_before_first_knot(index, failure):
    def validate(i, leg, q):
        if i != index:
            return True
        if isinstance(failure, Exception):
            raise failure
        return failure

    result, calls = _run(revalidate=validate)
    assert result["state"] == ("released_pending_verification" if index == 2 else "holding")
    assert result["actual_q"] == (float(index),) * 6
    assert result["release_count"] == calls.release_world.call_count == int(index == 2)
    calls.observe.assert_not_called()


@pytest.mark.parametrize("failure", [False, RuntimeError("private scene error")])
def test_release_world_failure_cannot_undo_confirmed_release(failure):
    result, calls = _run(release_world=failure)
    assert result["state"] == "released_pending_verification"
    assert result["release_count"] == result["confirmation_count"] == 1
    assert result["retained_count"] == 0
    assert calls.revalidate.call_count == 2
    calls.observe.assert_not_called()


@pytest.mark.parametrize("receipt", [
    None, {}, {"accepted": False, "overlap_rejected": True},
    {"accepted": True, "overlap_rejected": False}, {"accepted": True},
    {"accepted": 1, "overlap_rejected": True}, RuntimeError("map error"),
    {"accepted": True, "overlap_rejected": True, "ratio": float("nan")},
])
def test_observation_fails_closed_with_cargo_retained(receipt):
    result, calls = _run(observe=receipt)
    assert result["state"] == "released_pending_verification"
    assert result["release_count"] == result["retained_count"] == 1
    calls.observe.assert_called_once()


_RETREAT = _LEGS[2]
_KNOTS = _RETREAT.knots


@pytest.mark.parametrize("leg", [
    replace(_RETREAT, phase="carry"), replace(_RETREAT, name="place_release"),
    replace(_RETREAT, trajectory_request_id="unrelated"),
    replace(_RETREAT, trajectory_scene_revision="other"),
    replace(_RETREAT, robot_state_stamp_ns=_STAMP + 1),
    replace(_RETREAT, joint_names=OPERATION_JOINTS[::-1]),
    replace(_RETREAT, knots=_KNOTS[:1]), replace(_RETREAT, knots=_KNOTS[1:]),
    replace(_RETREAT, knots=(_KNOTS[0], _KNOTS[0], _KNOTS[-1])),
    replace(_RETREAT, knots=(_KNOTS[0], _KNOTS[-1], _KNOTS[1])),
    replace(_RETREAT, knots=(_KNOTS[0], replace(_KNOTS[1], positions=(2.0,) * 5), _KNOTS[-1])),
    replace(_RETREAT, knots=(replace(_KNOTS[0], positions=(2.001,) * 6), *_KNOTS[1:])),
])
def test_entire_chain_checked_before_first_dispatch(leg):
    result, calls = _run(legs=(*_LEGS[:2], leg))
    assert result["state"] == "holding"
    assert not calls.mock_calls


@pytest.mark.parametrize("kwargs", [
    {"legs": _LEGS[:2]}, {"q_hold": (0.0,) * 5}, {"q_hold": (0.1,) * 6},
    {"q_hold": (float("nan"),) * 6}, {"fault": "misspelled"},
])
def test_invalid_start_rejects_without_side_effects(kwargs):
    result, calls = _run(**kwargs)
    assert result["state"] == "holding" and not calls.mock_calls


def test_virtual_deadline_includes_both_settling_windows():
    legs = (*_LEGS[:2], _leg("place_retreat", "retreat", 2, 56 * _SECOND + 1))
    result, calls = _run(legs=legs)
    assert result["reason"] == "virtual_deadline"
    assert result["virtual_ns"] <= 60 * _SECOND
    assert result["state"] == "released_pending_verification"
    calls.observe.assert_not_called()


@pytest.mark.parametrize("port", ["revalidate", "release_world", "observe"])
def test_receipt_after_wall_deadline_cannot_authorize_next_stage(monkeypatch, port):
    now = time.monotonic()
    monkeypatch.setattr(feedback, "time", SimpleNamespace(monotonic=lambda: now))

    def delayed(*args):
        nonlocal now
        now += 61
        return dict(revalidate=True, release_world=None,
                    observe=dict(accepted=True, overlap_rejected=True))[port]

    result, calls = _run(**{port: delayed})
    assert result["reason"] == "feedback_deadline" and not result["accepted"]
    assert result["release_count"] == result["retained_count"] == int(port != "revalidate")
    assert calls.observe.call_count == int(port == "observe")
