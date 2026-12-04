# 2026-09-15 12:50 -- ACTIVE-VIEW-1 detector-miss active viewpoint recovery

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: ACTIVE-VIEW-RECOVERY-20260915
- subtask: ACTIVE-VIEW-1
- base_revision: afe851efa1df14c4acedeacabd0f609d4e5b4d48
- started_at: 2026-09-15T12:34:22+08:00
- completed_at: 2026-09-15T12:50:41+08:00

## Summary

Implemented the approved ROS-free detector-miss active viewpoint recovery
slice on satellite branch `agent/eng/active-view-1` (worktree
`/tmp/elfin_humble_ws_active_view_1`, base `afe851e`, plan revision
`1b0abd0`): the three-frame measured-window classifier with the eight
contract terminal reasons, the bounded five-candidate pickup-observe
library with deterministic ranking, the 3-view/15 s measured-stamp budget
with the two-view no-gain stop, and the saved PF-R7 G4 replay acceptance.
No Gazebo, no PF-R7 changes, no master merge.

## Requirement

`docs/plans/active_view_detector_miss_recovery.md` (status: approved),
reviews approval at plan revision 1b0abd0 in
`docs/agents/discuss/2026-09-15_1219_active-view-1-detector-miss-recovery.md`.

## Changed

- `src/luggage_planning/luggage_planning/active_view_recovery.py` (new):
  frozen measured window values (`RecoveryWindow`/`FrameObservation` with
  GT/eval/sim forbidden-key scan), state/health/classification gates,
  `ActiveViewRecoveryPolicy` implementing the `ExplorationPolicy` shape,
  `RecoveryCandidateRanker` extending `CargoNBVPlanner` with a task-space
  adapter over `constrained_view_planner` admissibility/coverage. Pure
  stdlib; elapsed budget from acquisition stamps only.
- `src/luggage_planning/scripts/distill_active_view_fixture.py` (new):
  bounded distiller of the six PF-R7 G4 standard seeds into
  `src/luggage_planning/test/data/active_view_pfr7_g4_windows.json`
  (26 KiB) with full measured-data provenance (window stamp rule,
  snapshot-content association, settled/TF rules, dump-world->base rig
  offset measured from the pass trials).
- `src/luggage_planning/test/test_active_view_recovery.py` (new): 64
  tests in four groups (classification matrix, candidate matrix, PF-R7
  replay, contract compatibility).
- `src/luggage_planning/config/active_view_recovery.yaml.example` (new).

## Verification

All in the satellite worktree, no Gazebo:

- `PYTHONPATH=src/luggage_planning python3 -m pytest -q src/luggage_planning/test/test_active_view_recovery.py` x3: 64 passed each run; decision/candidate fixture sha256 identical across the three runs (`a2f1cf2dd8c60732...`).
- `PYTHONPATH=src/luggage_planning python3 -m pytest -q src/luggage_planning/test/test_sim_r1_contracts.py`: 14 passed, 14 subtests passed.
- `python3 -m py_compile src/luggage_planning/luggage_planning/active_view_recovery.py`: ok.
- `git diff --check` on the task branch: clean.

Replay acceptance: standard_00/01/02 -> `RECOVERY_SUCCEEDED` with zero
candidates (production proposal exists); standard_03/04/05 ->
cargo-present/incomplete from measured inputs with exactly one bounded
first view (`lateral_left`), hint confidences 0.116/0.0565/0.153 all
below the unchanged 0.20 production floor.

## Result

pass at e359266db3a58a944accae6d4d564def2422d3b8 (task branch
`agent/eng/active-view-1`, not merged to master).

## Pointers

- Evidence: `docs/status/evidence/active_view/2026-09-15_active-view-1/summary.json`
- Discuss thread: `docs/agents/discuss/2026-09-15_1219_active-view-1-detector-miss-recovery.md`
- Plan: `docs/plans/active_view_detector_miss_recovery.md`
- Deferred to ACTIVE-VIEW-2: perception diagnostic-hint publication,
  ROS/action orchestration, MoveIt hard gates, settle/return-to-observe,
  one bounded sim campaign, hardware verification.
