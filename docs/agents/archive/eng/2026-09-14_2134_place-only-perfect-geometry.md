# 2026-09-14 — POS-1 place-only perfect-geometry streaks pass

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PLACE-ONLY-20260914
- subtask: POS-1
- base_revision: 88ae2db
- started_at: 2026-09-14T10:06:50+08:00
- completed_at: 2026-09-14T21:34:00+08:00

## Summary

Three consecutive P0-P4 place-only streaks passed 5/5 on one clean commit
(`623395b`, branch `agent/eng/pos1-g1`, 35 commits over base `88ae2db`) with all
plan guards green: single `/clock` publisher, zero detector calls, zero
unexpected motion-segment names, no RTF<0.8 window longer than 5 s, teardown
residuals 0. Evidence: `docs/status/evidence/place_only/20260914_pos1/`
(50 MiB total; every failed attempt bundle retained under `streak_*/attempt_*`).

## Root causes fixed on the way (fail-code forensics)

The 15 pre-reboot failures hid one production defect and four robustness holes
behind misleading `PLACE_PLAN_*` codes — the PlanMotion action wraps plan and
execute, so execution failures are labeled as plan failures:

1. **Cartesian trajectories ignored velocity scaling** (production,
   `luggage_planning/motion_executor.py`): Humble `GetCartesianPath` solutions
   carry no usable `time_from_start`; executing them raw raced the arm at ~0.75
   m/s regardless of the profile's 0.15 scaling, freezing the base joint 0.59
   rad short in goal-time violations. Fixed by `_retime_cartesian_solution`
   (linear per-step timing bounded by scaled joint limits); the two
   `max_acceleration_scaling_factor = _ACC_SCALE` constant-vs-parameter bugs
   fixed alongside. This was the P1-traverse killer.
2. **Retry from a moving arm** (eval driver): the one-replan retry fired while
   the arm was still decelerating from a goal-time abort; `_wait_arm_settle`
   (joint stillness, bounded) now runs before the retry and before setup.
3. **PlanMotion cancel was accepted but ignored** (production,
   `motion_planner_node.py` + executor): the execute callback blocked on the
   inner action and never propagated cancellation, so a timed-out 60 s+
   near-singular `place_exit` kept grinding while the driver proceeded; a
   cancel-watcher in `_wait_goal` now cancels inner handles.
4. **Exit timeout too tight for scaled paths** (driver): `place_exit` gets
   `max(plan_timeout, 150 s)` so it completes instead of being cancelled
   mid-door.
5. **ACM touch call timeout was case-fatal** (driver): one idempotent
   settle-and-retry on `set_place_support_touch` (a transient stack stall
   aborted a P2 as `PLACE_PLAN_descend`).

## Acceptance evidence

- Streaks 1-3 at `623395b`: 5/5 each, `streak_pass=true`, P3 negative
  assertion and P4 safe-alternative pass first-try, no case retries.
- Contract evidence at `623395b` (`contract_tests_and_scans.txt`):
  luggage_packing 83 passed; luggage_planning 235 passed + 14 subtests;
  luggage_gazebo 82 passed; static scan clean vs `88ae2db` (no new
  Gazebo/eval-truth imports, eval-only not a production default); colcon build
  exit 0. Focused fixture tests 3x 25 passed, zero retries
  (`focused_unit_tests_3x.txt`).

## Flags for reviews

- Production-code changes discovered by the eval (items 1 and 3 above) need an
  audit pass; they change motion timing and cancellation semantics for every
  PlanMotion consumer.
- The profile's `min_support_ratio: 0.55` (mixed-height stacked support) and
  `hull_margin: 0.01` are eval-only deviations, flagged in
  `place_only_profile.yaml` and the dispatch thread.
- Branch is not merged to `master`: the shared main tree carries other
  sessions' uncommitted edits in the same packages. Merge direction belongs to
  reviews.

## Correction -- eng/claude -- 2026-09-15 12:15 -- claude-code/glm-5.3

The "luggage_gazebo 82 passed" acceptance line reflects the pre-merge branch
(`623395b`), which predates `07d5e8d` (PF-R10 G6 spawner contract change).
Post-merge, the single red is that stale test — not a POS-1 code regression —
and is fixed by the test rewrite on `test-triage-20260915` (see the correction
block in `docs/status/evidence/place_only/20260915_pos1_integration/contract_tests_and_scans.txt`).

## Requirement

- Close POS-1 place-only perfect-geometry acceptance with three consecutive
  clean streaks and contract checks on one exact revision.

## Result

- pass; passing commit `623395b` with the post-merge correction noted above.

## Pointers

- `docs/status/evidence/place_only/20260914_pos1/`
- `docs/status/evidence/place_only/20260915_pos1_integration/contract_tests_and_scans.txt`
- `docs/agents/discuss/2026-09-14_0924_place-only-perfect-geometry.md`
