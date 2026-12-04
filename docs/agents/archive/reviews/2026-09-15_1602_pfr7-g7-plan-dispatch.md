# 2026-09-15 -- PF-R7 G7 plan and dispatch

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Approved generation 7 from clean base `d08963605c1fdbcb26a5a573ddeb510ad6aa1a73` and dispatched it to `test/cursor/grok-4.6`. G7 imports the latest standard classifications, treats G6 `standard_02` as a valid known miss, scans only `standard_10..15` until nine proposal-available standard seeds are frozen, and permits exactly one unchanged-threshold live only after the offline, evidence and scan gates pass. The plan is committed at `22c5a5c8107521e13519eff9dd3bc18180e90260`.

## Acceptance

- Clean exact descendant and overlay, three consecutive focused-suite passes, affected Gate4/RSS regressions, strict offline replay with finite GT-associated IoU/confidence, one bounded scan yielding at least nine frozen standard seeds, then exactly one live with all G4 per-case bars, three accepted slots, C2 pass, capture health and zero residuals.
- A scan below nine, live seed exhaustion, eligible failure, invalid evidence/infrastructure, C2 failure or budget stop is not pass and must preserve the plan's T2 bundle before teardown; no threshold change, seed reuse or automatic second live.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| PF-R7 G7 | `cursor/grok-4.6` | `PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10` | `d08963605c1fdbcb26a5a573ddeb510ad6aa1a73` | G7 eval-only import, strict preflight, tail scan and one bounded live | Full committed plan completion gates | Focused suite x3, Gate4, RSS, strict preflight, one scan and conditional one live | Clean passing descendant plus `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_<commit>/` |

## Risks

- The registered Cursor session heartbeat is stale and supports file polling only. The runnable mailbox row is ready, but Cursor must first acknowledge the superseded G6 stop before claiming G7.
- Nine standard seeds provide three substitutes, not a guarantee against every exclusion pattern; exhaustion remains a fail-closed inconclusive stop.
- The repository-wide agent contract checker has eight pre-existing unrelated findings: `docs/agents/eng/2026-09-14_1035_sim-r1-2-exploration-policy.md` lacks `started_at`, `completed_at`, `## Requirement` and `## Result`; `docs/agents/eng/2026-09-14_2134_place-only-perfect-geometry.md` lacks `## Pointers`, `## Requirement` and `## Result`; `docs/agents/test/2026-09-15_1041_pfr7-g4-offline.md` lacks `revision`. G7's new plan/thread/note were not flagged.

## Pointers

- `docs/plans/pf_r7_generation7_deeper_standard_matrix.md`
- `docs/agents/discuss/2026-09-15_1600_pf-r7-generation7-seed-reserve.md`
- `docs/agents/discuss/2026-09-15_1425_pf-r7-generation6-offline-locked-lowconf.md`
- `docs/agents/reviews/2026-09-15_1546_pfr7-g6-result-review.md`
- `.cursor/rules/sim-lifecycle.mdc`
- `.cursor/rules/debug-evidence.mdc`
