# 2026-09-15 -- PF-R7 G6 offline-lock review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Kept PF-R7 G5 as `inconclusive/time_budget`, accepted its standard-seed scan,
and superseded live closure with generation 6. G6 forbids runtime dependency
installation, verifies the local low-confidence path before Gazebo, and makes
missing/null low-confidence proof fail closed before one unchanged-threshold
bounded live campaign.

## Acceptance

- `YOLO_AUTOINSTALL=false` and both offline flags are verified in a fresh
  sourced-overlay child before the simulator starts.
- A saved miss produces a matching low-confidence trace within `30s` without
  network, installer processes or package/cache mutation.
- Null/absent confidence or IoU, dependency failure and evaluator timeout
  cannot classify as `known_detector_miss`.
- G5 seed matrix `00/01/02/06/07/09` is imported without another scan.
- One clean live preserves `0.20`, `0.95`, support-ready `8.000s`, recovery,
  geometry and C2 bars and passes three consecutive slots with zero residuals.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| PF-R7 generation 6 | `cursor/grok-4.6` | PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10 | `5f432ac8796fa5cc86c67dfa8d21191cb0c6e9c7` | Offline-lock and miss-proof repair followed by one imported-matrix live | Exact G6 plan completion gate | Focused 3x, Gate4, RSS, offline preflight, one bounded live | Clean commit, complete evidence, owner Result |

## Risks

- G5 `carryon_03/04` manifests contain null confidence/IoU and cannot be reused
  as valid known-miss proof.
- Disabling auto-install without proving the local dependency is usable would
  merely turn the long timeout into missing evidence; G6 therefore stops
  before acquiring Gazebo if the preflight fails.

## Pointers

- `docs/plans/pf_r7_generation6_offline_locked_lowconf.md`
- `docs/agents/discuss/2026-09-15_1425_pf-r7-generation6-offline-locked-lowconf.md`
- `docs/agents/discuss/2026-09-15_1153_pf-r7-generation5-standard-seed-scan.md`
- `2c6c48ba8576625a9ad9008f52acc1afa4300d45`
