# 2026-09-21 -- Selection-stage place probe wired behind --place-probe

- role: eng
- agent: claude-code
- model: glm-5.3
- cli: claude-code
- status: open

## Summary

Connected the row-level MoveIt probe to MOTION-OCC candidate selection:
`motion_occ_eval_driver` passes `probe_fn` to `PlacePathPlanner.plan`, so
occupancy-feasible rows are IK/cartesian-checked via
`/motion_planner/probe_motion_segment` before `select_trajectory` picks
the winner. User-directed ("先添加功能，并提供开关。可以关掉"). Offline
tests pass; sim verification pending the A1 hull blocker (not this change).

Thread: [2026-09-20_1538_motion-occ-place-paths](../discuss/2026-09-20_1538_motion-occ-place-paths.md).

## Changes

1. `src/luggage_gazebo/scripts/motion_occ_eval_driver.py` (untracked file
   of the current wave): `_place_probe_fn(slots)` builds one cartesian
   carry segment per row mirroring the executed traverse (tool-down at the
   slot's place yaw, OMPL fallback allowed, waypoints map->world); called
   from `_place_slot_for` inside `plan()`.
2. Switch `--place-probe on|off` (default on), stripped via
   `parse_known_args` so the shared place parser never sees it. `off`
   restores occupancy-only selection.
3. Fail-open policy: service down at selection → `probe_fn=None`,
   `mode: service_unavailable`; per-row timeout (10 s) leaves the row
   unprobed, never infeasible; circuit breaker after 3 consecutive
   fail-opens. `fraction=-1.0` reaches the gate unblanked so it rejects.
4. Attribution + measurement: rows record `probe_s`; `candidates.json`
   and `suite.json` carry `place_probe` aggregates (mode, probed,
   ik_reject, fraction_reject, unavailable, sec). Probe latency was never
   measured before (POS-1 evidence recorded verdicts only); the first
   scored run now yields p50/p95-grade per-row data for free.
5. `src/luggage_gazebo/test/test_motion_occ_place_probe.py`: 11 unit
   tests — segment semantics, gate field write-back, -1 fraction pass
   -through, ik-vs-fraction counting, fail-open untouched rows, circuit
   breaker reset, service-down mode, empty waypoints, switch parsing.

## Evidence

- Offline: 11 new + 40 regression tests pass
  (`test_place_path_planner`, `test_home_arm_containment`,
  `test_place_only_fixture`) on sourced humble install with `src` first on
  `PYTHONPATH`.
- Sim: not run — A1 is still blocked by the uncommitted hull regression
  (20/20 `outside_hull`, see the 20:45 thread reply). No simulation claim.

## Follow-ups

- First scored A1 run should read `suite.json place_probe` for the actual
  probe cost and decide whether row-probing all K×4 rows needs a top-N cap.
- The `occupancy_blind` gate still only watches `n_rows < 2`; probe-based
  rejection reasons (`ik_failed`, `cartesian_fraction_*`) are not part of
  that gate.

## Pointers

- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
- `src/luggage_gazebo/test/test_motion_occ_place_probe.py`
