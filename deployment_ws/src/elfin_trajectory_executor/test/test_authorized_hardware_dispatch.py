"""Strict authorization at the action and fake CPS boundaries."""
from copy import deepcopy
import math
import threading
import time

import pytest
from luggage_msgs.srv import AuthorizeHardwareLegV1 as Auth
from elfin_trajectory_executor.hardware_authorization import trajectory_digest
from elfin_trajectory_executor.huayan_interface import RESULT_INVALID_GOAL, RESULT_SUCCESSFUL
from .test_fake_cps_execute import _iface, _q, _traj


@pytest.fixture
def leg():
    iface, cps, _ = _iface(strict_hardware=True)
    trajectory = _traj([_q(i*.1) for i in range(4)], [0., .5, 1., 1.5])
    for p in trajectory.points:
        p.velocities, p.accelerations = [0.]*6, [0.]*6
    req = Auth.Request(command=Auth.Request.AUTHORIZE, authorization_id='once',
        request_id='operation', plan_digest='b'*64, leg_index=3, leg_name='carry',
        trajectory_digest=trajectory_digest(trajectory), profile_digest=iface.profile_digest,
        expected_backend='waypoint', controller_session=iface.vacuum_sample.source_instance,
        expires_monotonic_ns=time.monotonic_ns()+2_000_000_000)
    return iface, cps, trajectory, req


def execute(iface, trajectory):
    return iface.execute(trajectory, lambda _: None, threading.Event(), goal_id='fjt')


@pytest.mark.parametrize('change', ['delete', 'position', 'timestamp', 'velocity', 'acceleration',
                                    'order', 'backend', 'limits', 'session', 'expire'])
def test_changed_after_grant_never_writes_cps(leg, change, monkeypatch):
    iface, cps, trajectory, req = leg
    grant = iface.authorization
    assert grant.handle(req, Auth.Response()).accepted
    changed = deepcopy(trajectory)
    knot = changed.points[1]
    if change == 'delete':
        del changed.points[1]
    elif change == 'position':
        knot.positions[1] += math.radians(.1)
    elif change == 'timestamp':
        knot.time_from_start.nanosec += 1_000_000
    elif change == 'velocity':
        knot.velocities[4] += .001
    elif change == 'acceleration':
        knot.accelerations[1] += .001
    elif change == 'order':
        changed.joint_names.reverse()
    elif change == 'backend':
        iface._execution_backend = 'servo_j'
    elif change == 'session':
        from dataclasses import replace
        iface.vacuum_sample = replace(iface.vacuum_sample, source_instance='different')
    elif change == 'expire':
        monkeypatch.setattr(time, 'monotonic_ns', lambda: req.expires_monotonic_ns)
    elif change == 'limits':
        cps.joint_max_vel[2] -= .1  # Same effective scalar cap, different live readback.
    if change == 'order':
        with pytest.raises(ValueError):
            grant.reserve(changed)
    else:
        assert grant.reserve(changed) == (change == 'limits')
    assert execute(iface, changed) == RESULT_INVALID_GOAL
    assert not cps.waypoint_args and not cps.push_batches


def test_exactly_one_use_preserves_every_knot_and_zero_radius(leg):
    iface, cps, trajectory, req = leg
    grant = iface.authorization
    assert execute(iface, trajectory) == RESULT_INVALID_GOAL
    assert grant.handle(req, Auth.Response()).accepted
    assert grant.reserve(trajectory)
    assert not grant.reserve(trajectory)
    assert execute(iface, trajectory) == RESULT_SUCCESSFUL
    assert grant.finish(True)
    assert len(cps.waypoint_args) == len(trajectory.points)
    for i, args in enumerate(cps.waypoint_args):
        assert args[4] == pytest.approx(_q(i*.1))
        assert args[7:10] == (18., 20., 0.)
    cps.waypoint_args.clear()
    assert not grant.handle(req, Auth.Response()).accepted
    assert not grant.reserve(trajectory)
    assert execute(iface, trajectory) == RESULT_INVALID_GOAL
    assert not cps.waypoint_args and not cps.push_batches


def test_recheck_exact_knots_at_cps_boundary(leg):
    iface, cps, trajectory, req = leg
    assert iface.authorization.handle(req, Auth.Response()).accepted
    assert iface.authorization.reserve(trajectory)
    trajectory.points[1].velocities[0] = .1
    assert execute(iface, trajectory) == RESULT_INVALID_GOAL
    assert not cps.waypoint_args


@pytest.mark.parametrize('field', ['authorization_id', 'plan_digest', 'request_id', 'leg_name',
                                   'trajectory_digest', 'profile_digest', 'expected_backend',
                                   'controller_session'])
def test_refuse_incomplete_grant(leg, field):
    iface, cps, trajectory, req = leg
    setattr(req, field, '')
    assert not iface.authorization.handle(req, Auth.Response()).accepted
    assert not iface.authorization.reserve(trajectory)
    assert not cps.waypoint_args


@pytest.mark.parametrize('when', ['before_grant', 'pending', 'reserved', 'after_success'])
def test_hardware_stop_is_correlated_across_fjt_binding(leg, when):
    iface, cps, trajectory, req = leg
    grant = iface.authorization
    stop = Auth.Request(command=Auth.Request.STOP, controller_session=req.controller_session,
                        authorization_id=req.authorization_id)
    if when == 'before_grant':
        assert not grant.handle(stop, Auth.Response()).accepted
        assert not grant.handle(req, Auth.Response()).accepted
        assert not grant.reserve(trajectory)
        return
    assert grant.handle(req, Auth.Response()).accepted
    if when != 'pending':
        assert grant.reserve(trajectory)
    if when == 'after_success':
        assert execute(iface, trajectory) == RESULT_SUCCESSFUL
        assert grant.finish(True)
        cps.waypoint_args.clear()
    assert grant.handle(stop, Auth.Response()).accepted
    if when == 'reserved':
        from elfin_trajectory_executor.huayan_interface import RESULT_PREEMPTED
        assert execute(iface, trajectory) == RESULT_PREEMPTED
        assert not grant.finish(False)
    assert not grant.reserve(trajectory)
    reply = grant.handle(stop, Auth.Response())
    assert reply.goal_id == (req.authorization_id if when == 'pending' else 'fjt')
    assert not reply.succeeded and not cps.waypoint_args
    assert iface.last_stop.stop_confirmed and iface.last_stop.goal_id == reply.goal_id
    assert cps.calls.count('HRIF_GrpStop') == 1


@pytest.mark.parametrize('error_rad, accepted', [(.0079, True), (.0081, False), (.015, False)])
def test_controller_in_pose_still_requires_measured_endpoint(leg, monkeypatch, error_rad, accepted):
    iface, cps, trajectory, req = leg
    waypoint = cps.HRIF_WayPoint

    def offset_endpoint(*args):
        result = waypoint(*args)
        if len(cps.waypoint_args) == len(trajectory.points):
            cps.positions[5] += math.degrees(error_rad)
        return result

    monkeypatch.setattr(cps, 'HRIF_WayPoint', offset_endpoint)
    # Ensure measured progress on joint 2 even with the final joint 6 error.
    trajectory.points[-1].positions[1] = math.radians(2.)
    req.trajectory_digest = trajectory_digest(trajectory)
    assert iface.authorization.handle(req, Auth.Response()).accepted
    assert iface.authorization.reserve(trajectory)
    assert (execute(iface, trajectory) == RESULT_SUCCESSFUL) is accepted
    assert len(cps.waypoint_args) == len(trajectory.points)
    assert cps.stopped is (not accepted)
