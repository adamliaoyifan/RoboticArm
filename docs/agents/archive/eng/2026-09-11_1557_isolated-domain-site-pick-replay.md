# 2026-09-11 -- Isolated-domain site pick bag replay viz

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Added an offline mcap pick visualizer that re-runs the current YOLO + platform-free top estimator against recorded TCP/joints without joining the live sim graph. Perception never uses ROS. Optional MoveIt is plan-only on `ROS_DOMAIN_ID=42` (`ROS_LOCALHOST_ONLY=1`) and refuses domain `7`.

## Pointers

- `src/luggage_perception/scripts/site_pick_replay_viz.py`
- `src/luggage_perception/luggage_perception/eval/isolated_domain.py`
- `src/luggage_perception/luggage_perception/eval/site_pick_replay.py`
- `src/luggage_planning/launch/isolated_moveit.launch.py`
- `src/luggage_perception/test/eval/test_site_pick_replay.py`

## Notes

Pendant bags have no FollowJointTrajectory, so MoveIt overlay is a replan from the recorded start joints to the estimated attach pose, not a replay of a recorded plan. Do not `ros2 bag play` onto domain 7 or the real arm.
