# 2026-09-21 -- Observe-return is pose-only; place_exit missed j1

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Return-to-observe is two pose-only stages. It does not replay the inbound place trajectory. Box 0 failed on `place_exit` (cartesian portal pose `[1,0,0,0]`) with `elfin_joint1` GOAL_TOLERANCE_VIOLATED; `goto_observe` never ran. Offline reverse of inbound joints would still hop `j5` by π if transit is included, and a naive reverse of descend would re-enter the placed box. MOTION-OCC stays open.

## Pointers

- `docs/status/evidence/motion_occ/2026-09-21_1838/observe_return_diagnosis.md`
- `src/luggage_gazebo/scripts/place_smoke_driver.py` (`_exit_to_portal`, `_home_arm`)
- `src/luggage_planning/scripts/motion_planner_node.py` (`GoToRobotPose`)
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
