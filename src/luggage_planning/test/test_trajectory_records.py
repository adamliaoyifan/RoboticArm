"""Shared boundary serialization preserves winding, derivatives and exact time."""
from luggage_planning.adapters.trajectory_records import _leg_record, _route_motion_messages, _route_carry_segments
from luggage_planning.planning_contract.graph import TimedTrajectory


def test_joint_rows_preserve_winding_and_nanoseconds():
    names = tuple('elfin_joint'+str(i) for i in range(1, 7))
    positions = ((0., .2, -.3, .4, -.5, -6.), (.1, .3, -.2, .5, -.4, 6.))
    velocities = ((.01,)*6, (.02,)*6)
    accelerations = ((.001,)*6, (.002,)*6)
    times = (0, 1_000_000_007)
    trajectory = TimedTrajectory(names, positions, velocities, accelerations, times)
    record = _leg_record('carry', trajectory, 'request', 'scene', 123)
    messages = _route_motion_messages([record], dict(request_id='request', scene_revision='scene'))
    legacy = _route_carry_segments([record], None)
    for i, point in enumerate(legacy[0].joint_waypoints):
        assert tuple(point.positions) == positions[i]
        assert tuple(point.velocities) == velocities[i]
        assert tuple(point.accelerations) == accelerations[i]
        assert point.time_from_start.sec*10**9+point.time_from_start.nanosec == times[i]
    assert len(messages) == 1
    assert messages[0].segment_type == 'joint_path'
    assert record['joint_trajectory']['joint_names'] == list(names)
    assert record['request_id'] == 'request' and record['stamp_ns'] == 123
