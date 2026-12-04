# 2026-09-20 -- MOTION-OCC goto replay capture

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: open
- parent: REAL-SCENARIO-20260920
- subtask: MOTION-OCC
- base_revision: dbc751fe43360a419c36813af12420ad659c6c03
- started_at: 2026-09-20T15:40:00+08:00
- completed_at: n/a

## Summary

A1 n=2 failed after a successful first place: `place_exit` drove back into the suitcase against `placed_0_0_0`. Capture now stores planned trajectories, PlanningScene geometry, and a joint ring so that failure can be replayed. `place_exit` now targets the opening portal. A1 `2026-09-20_2032` got past HOME; trial 1 died on occupancy-aware `PLACE_PLAN_transit` with a replayable dump.

## Requirement

- Occupancy-aware cartesian/OMPL plus multi-slot selector (RS-27).
- A1 n=2 must place the second box or dump `PLACE_PATH_INFEASIBLE` with ≥2 slots and ≥2 variants/slot.
- Failures must freeze T2 motion/perception boundaries before teardown, never `BIN_FULL`.
- Do not close OCC-1.

## Changed

- `src/luggage_planning/luggage_planning/motion_boundary.py`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `src/luggage_planning/luggage_planning/planning_scene_client.py`
- `src/luggage_planning/scripts/motion_planner_node.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py`
- `scripts/motion_occ_place_path_run.sh`
- `src/luggage_planning/test/test_motion_boundary.py`

## Verification

- `PYTHONPATH=src/luggage_planning:src/luggage_packing:src/luggage_description python3 -m pytest -q src/luggage_planning/test/test_motion_boundary.py src/luggage_planning/test/test_occupancy_place_paths.py src/luggage_planning/test/test_place_path_planner.py src/luggage_planning/test/test_vacuum.py`: 35 passed, 5 skipped.
- `scripts/motion_occ_place_path_run.sh --out docs/status/evidence/motion_occ/2026-09-20_2032 --n 2`: exit 1; `capture_complete=true`; fail_codes `COVERAGE_LOW`, `PLACE_PLAN_transit`; teardown residual 0.

## Result

- open; A1 second-carry still `PLACE_PLAN_transit` (occupancy-aware, replayable).

## Pointers

- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
- `docs/status/evidence/motion_occ/2026-09-20_1603/`
- `docs/status/evidence/motion_occ/2026-09-20_2032/`
- `docs/plans/motion_occ_occupancy_aware_place_paths.md`
