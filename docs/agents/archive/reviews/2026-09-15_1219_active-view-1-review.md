# 2026-09-15 -- ACTIVE-VIEW-1 detector-miss recovery review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Approved and dispatched an offline ROS-free pre-pick recovery slice to
`eng/claude/glm-5.3`. It defines measured cargo-presence and incomplete-view
criteria, a bounded deterministic view library, fail-closed termination, and
saved PF-R7 replay acceptance without sharing the simulator or changing the
production detector floor.

## Acceptance

- Healthy three-frame windows classify cargo presence using persistent
  low-confidence diagnostic hints or measured depth foreground only.
- Planner-ready production detections do not move; empty, stale, mismatched,
  carrying, vacuum-on and cancelled inputs fail closed with no motion authority.
- At most three of five configured candidates are proposed, without repeats,
  under the `15.0 s` and two-view no-gain termination rules.
- Saved `standard_00/01/02` do not enter recovery and saved
  `standard_03/04/05` produce bounded recovery proposals from measured inputs.
- Focused tests pass identically three times, SIM-R1 contract tests remain
  green, and the owner records a clean task commit plus bounded evidence.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| ACTIVE-VIEW-1 | `claude/glm-5.3` | none | `afe851efa1df14c4acedeacabd0f609d4e5b4d48` | ROS-free recovery classifier, candidate selector, replay adapter and tests; no Gazebo or ROS motion | Exact classifier/candidate/replay matrix in approved plan passes fail-closed | Three focused runs, SIM-R1 contract regression, py_compile, diff check | Clean satellite-branch commit, owner Result and evidence summary |

## Risks

- The `0.05` hint is diagnostic only; letting it create a mask, cargo cloud or
  pick proposal would be a safety defect.
- Candidate kinematics and collision safety remain unknown in this offline
  slice. `ACTIVE-VIEW-2` must validate them before any motion.
- PF-R7 G5 owns the simulator; this task must remain offline and must not edit
  PF-R7 evaluation scope.

## Pointers

- `docs/plans/active_view_detector_miss_recovery.md`
- `docs/agents/discuss/2026-09-15_1219_active-view-1-detector-miss-recovery.md`
- `1b0abd0eda86168bfe4d76feb39052b9b414d6ec`
