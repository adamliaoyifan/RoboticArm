"""Controller coordinates, complete knots and profile boundaries."""
import os
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.trajectory_quality import (
    EXPLORE_QUALITY_LIMITS, OBSERVATION_RETURN_QUALITY_LIMITS,
    TrajectoryQualityMetrics, validate_and_measure_trajectory_quality)


def trajectory(angles, seconds=1):
    zeros = (0.,)*6
    points = [NS(positions=(a,)+zeros[1:], velocities=zeros, accelerations=zeros,
                 time_from_start=NS(sec=i*seconds//(len(angles)-1), nanosec=0))
              for i, a in enumerate(angles)]
    return NS(joint_names=OPERATION_JOINTS, points=points)


def measure(path, limits=OBSERVATION_RETURN_QUALITY_LIMITS):
    return validate_and_measure_trajectory_quality(path, canonical_joints=OPERATION_JOINTS,
                                                   limits=limits)


def test_inclusive_return_limits_preserve_turns():
    path = trajectory([-4., 1.5, 5., 1., -2.], 90)
    result = measure(path)
    assert result.accepted and result.reason is None
    assert result.metrics == TrajectoryQualityMetrics(90., 5.5, 9., 16.)
    assert measure(path, EXPLORE_QUALITY_LIMITS).reason == 'EXPLORATION_EXCESSIVE_JOINT_EXCURSION'
    path.points[-1].time_from_start.nanosec = 1
    assert measure(path).reason == 'EXCESSIVE_DURATION'


@pytest.mark.parametrize('angles,seconds,reason', [
    ([0., .1], 120, 'EXCESSIVE_DURATION'),
    ([-3., 3.], 10, 'EXCESSIVE_JOINT_STEP'),
    ([-4.6, 0., 4.6], 10, 'EXCESSIVE_JOINT_EXCURSION'),
    ([0., 4.1, 0., 4.1, 0.], 10, 'EXCESSIVE_JOINT_TRAVEL'),
])
def test_runaway_return_refused(angles, seconds, reason):
    result = measure(trajectory(angles, seconds))
    assert not result.accepted and result.reason == reason
    assert result.metrics.duration_s == seconds


@pytest.mark.parametrize('field', ['positions', 'velocities', 'accelerations'])
@pytest.mark.parametrize('values', [(), (0.,)*5, (float('nan'),)*6, (float('inf'),)*6])
def test_bad_knot(field, values):
    path = trajectory([0., .1])
    setattr(path.points[-1], field, values)
    result = measure(path)
    assert not result.accepted and result.metrics is None
    assert result.reason == 'INVALID_TRAJECTORY'


@pytest.mark.parametrize('change', [
    lambda t: setattr(t, 'joint_names', OPERATION_JOINTS[::-1]),
    lambda t: t.points.pop(),
    lambda t: setattr(t.points[0].time_from_start, 'nanosec', 1),
    lambda t: setattr(t.points[1].time_from_start, 'sec', 0),
    lambda t: setattr(t.points[1].time_from_start, 'sec', -1),
    lambda t: setattr(t.points[1].time_from_start, 'sec', 2**31),
    lambda t: setattr(t.points[1].time_from_start, 'nanosec', 10**9),
    lambda t: setattr(t.points[1].time_from_start, 'nanosec', -1),
])
def test_bad_order_or_time(change):
    path = trajectory([0., .1])
    change(path)
    assert measure(path).reason == 'INVALID_TRAJECTORY'


@pytest.mark.skipif(not os.environ.get('WAVE0_EVIDENCE_ROOT'), reason='requires frozen Wave 0 CDRs')
def test_wave0_dispatched_observations():
    from moveit_msgs.action import MoveGroup
    from rclpy.serialization import deserialize_message

    root = Path(os.environ['WAVE0_EVIDENCE_ROOT'])
    results = []
    for goal in root.glob('R*/world/operation/driver/*_observe_*_dispatch_goal.cdr'):
        index, name = goal.stem.split('_', 1)
        plan = goal.with_name(f"{int(index)-3:04d}_{name.removesuffix('_dispatch_goal')}_result.cdr")
        response = deserialize_message(plan.read_bytes(), MoveGroup.Impl.GetResultService.Response)
        verdict = measure(response.result.planned_trajectory.joint_trajectory)
        assert verdict.accepted, (plan, verdict)
        results.append(verdict.metrics)
    assert len(results) == 63
