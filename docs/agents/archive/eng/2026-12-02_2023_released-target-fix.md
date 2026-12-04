# Released target mismatch repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CANONICAL-GEOMETRY-20261202
- subtask: RELEASE-TARGET
- base_revision: 9fe2faf8
- started_at: 2026-12-02T20:20:09+08:00
- completed_at: 2026-12-02T20:23:55+08:00

## Summary

Confirmed actual failure compared FK-derived release target to requested nominal layout target. Original captured input gives0.106 micrometre position residual and2.488e-7rad rotation; authority matches derived pose. This is not observed physical displacement. Fixed identities separately without changing geometry/tolerances.

## Requirement

Diagnose actual operands before repair; preserve target-change rejection, collision checks and no extra observation policy. Scoped offline repair; no live retry.

## Changed

- d6e839e1: explicit released_box_target callback, canonical dual identity check, bounded diagnostics, architecture and behavior/native tests.
- c7b41100: detailed source/measurement/verification report.

## Verification

-728 installed tests including real native suffix controls;367 install checks;257 installed product modules and zero source imports.
-Original captured FK and actual geometry match authority. Runtime boundary original passes; changed nominal, changed derived and missing derived refuse.
-No original full-world native replay or live closure claimed; no sim launched, native processes exited.

## Result

- pass: scoped defect repaired and offline regression verified; live single/three and actual shrink remain not_evaluated.

## Pointers

- `build/agent-worktrees/canonical-phase-geometry-20261202/docs/status/RELEASED_TARGET_FIX_20261202.md`
- `docs/status/evidence/released_target_fix/20261202/probe.json`
- `docs/status/evidence/released_target_fix/20261202/recorded_boundary_controls.json`
- `docs/status/evidence/released_target_fix/20261202/behavior01/console.log`
