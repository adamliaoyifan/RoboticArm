# 2026-09-22 -- Wrist-free return and staging segments

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

`wrist_free_segments` (default `place_exit,stage_mid,stage_late,stage`) skips the three wrist refusals on empty-gripper return/staging legs while still recording `wrist_margin`. Excursion (3 rad/m) and collision stay. Placement legs remain locked. A0: 42 passed. No sim.

## Pointers

- `src/luggage_planning/luggage_planning/motion_executor.py`
- `src/luggage_planning/scripts/motion_planner_node.py`
- `src/luggage_planning/test/test_wrist_policy.py`
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
