# 2026-09-15 -- PF-R7 generation 4 steady-window review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

PF-R7 generation 3 remains a historical scored failure and is superseded by
generation 4 because the accepted rate-window definition changed. The complete
`carryon_00` replay shows no production `measure` plus
`DETECT_SUPPORT_STAMP_MISMATCH` pair; the failed denominator began during the
designed `hold_track` and support-history transition. Generation 4 keeps all
production parameters and thresholds unchanged, starts scoring at an
observable same-instance/generation support-history `5/5` boundary, and uses a
fixed half-open eight-second ROS-time interval.

## Acceptance

- `t_steady` is selected independently of `FULL_3D` success when an
  exact-stamp `measure` sample makes the owned support history `5/5`; it, first
  valid top and first `FULL_3D` must each occur within `1.4 s` of the accepted
  proposal.
- Every owned production emission in `[t_steady, t_steady + 8.000 s)` scores;
  no sliding, result-dependent trimming or extra warmup is allowed.
- Valid-top and `FULL_3D` rates remain `>=0.95`; proposal confidence remains
  `0.20`; all geometry, G6, resource, workload, repetition and evidence bars
  are exactly enumerated in plan revision `b339cf9aaa07b996f86eacb24db73021e3a66841`.
- The saved G3 dump must select frame 19/stamp `29.106`, report the available
  `140/141` tail, and refuse a G4 pass because it lacks a complete eight-second
  post-boundary interval.
- The final tested worktree and overlay are the same clean commit descending
  from `60dafb7`; a dirty eval-only spawner overlay cannot close PF-R7.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| PF-R7 | `cursor/grok-4.6` | PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10 | `60dafb7deee50a6f3a76d48076b743bf3e3e1bc8` | G4 evaluator boundary, clean overlay, one bounded serialized campaign | All per-case G0-G4/G6, three-slot, evidence and teardown bars in `b339cf9` | Focused classifier/reset/window 3x; affected Gate4 and PF-R10 RSS once; then exact bounded live command | One clean passing commit plus `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_<commit>/` |

## Risks

- Starting at first `FULL_3D` would make the success category choose its own
  denominator; the readiness boundary therefore uses support-history state.
- Extending a window until the ratio passes, or promoting the incomplete G3
  tail, would recreate the generation-3 ambiguity.
- Gazebo remains exclusive. No live G4 run is authorized until offline tests
  pass and any active simulator owner releases the slot.

## Pointers

- `docs/plans/pf_r7_generation4_steady_window_acceptance.md`
- `docs/agents/discuss/2026-09-15_1018_pf-r7-generation4-steady-window.md`
- `docs/agents/discuss/2026-09-14_1828_pf-r7-generation3-bounded-conditional-acceptance.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/offline_replay.md`
- `b339cf9aaa07b996f86eacb24db73021e3a66841`
