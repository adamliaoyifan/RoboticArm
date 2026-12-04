# 2026-10-04 -- ST09-I map stale refresh

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`MAP_STALE` still refuses a route whose live map observation is outside
the 10 s window. The selector now fetches the latest snapshot once more
and re-admits the same route. A second stale result is
`MAP_STALE_REPEATED` and keeps the planned revision, the live stamp, and
the joint legs. Reachable placement slots are ordered from the opening
inward. Run14 showed the repeated stale is a zero acquisition stamp, not
a revision change. G3 was not started.

## Changed

- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `src/luggage_packing/luggage_packing/placement_solver.py`
- `tests/st09_parallel/I/test_route_producer.py`
- `src/luggage_packing/test/test_placement_solver.py`

Worktree `/tmp/elfin-st09-converge-i`. Not committed.

## Verification

- `pytest tests/st09_parallel/I/test_route_producer.py` and `TestRankedFeasibleCandidates`: 20 passed.
- G2 run14: atlas loaded; placement `reachable:267`; first tried slot is the shallowest seeded slot (`untried_shallower_slot_indices` empty). Slot 656 planned `route-b-1862a9e7abd3` then `MAP_STALE_REPEATED`: `planned_map_revision=1`, `latest_map_revision=1`, `latest_acquisition_stamp_ns=0`, `now_ns=38350000000`, `stale_window_ns=10000000000`, 7 legs stored. Slot 638 cartesian fraction `0.283` at waypoint index 1. Final `PLANNING_BUDGET_EXHAUSTED`. Stack stopped.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run14_20261004/dumps/box_00_paths/candidates.json`
