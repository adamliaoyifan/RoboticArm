# 2026-09-15 -- PF-R7 G8 plan and dispatch

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Approved and dispatched PF-R7 generation 8 to `test/cursor/grok-4.6` from clean base `59b5060cbc18ffcc16aa1faca39ad70fe6b918e2`. G8 reuses the SHA-256-locked passing G7 offline and nine-seed scan, forbids another scan, adds deterministic staged controller readiness, permits at most one evidence-complete zero-attempt infrastructure restart, and runs at most one scored live with all product and C2 bars unchanged. The plan is committed at `d7c2e88ab5f58d6b2d843ce77978b380d4ae2fe1`.

## Acceptance

- Exact clean descendant and overlay; hash-valid G7 import; focused suite x3, Gate4/RSS and strict finite-IoU offline replay; staged robot-description/controller/joint-state readiness in at most two startup launches; exactly one scored three-slot live; all per-case G4, C2, capture-health and zero-residual gates pass.
- Restart is allowed only before case 1 for the explicit startup whitelist with `n_attempts=0`, complete T2, unchanged revision/config/matrix hashes and zero residuals. Any second startup failure or any post-case-start failure stops without another retry.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| PF-R7 G8 | `cursor/grok-4.6` | `PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10` | `59b5060cbc18ffcc16aa1faca39ad70fe6b918e2` | Hash import, startup ordering/gate, bounded pre-score restart and one scored live | Full committed-plan completion gates | Focused x3, Gate4, RSS, strict preflight, conditional startup restart and one scored live | Clean passing descendant plus `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g8/rev_<commit>/` |

## Risks

- The Cursor registry heartbeat is stale and file-only. G8 is ready in the mailbox, but Cursor must acknowledge the superseded G7 stop before claiming it.
- Restart permission must not become a hidden second scored campaign; the attempt ledger and case-start transition are acceptance evidence.
- The repository-wide contract checker has the same eight pre-existing unrelated note-format findings recorded by the G7 dispatch review.

## Pointers

- `docs/plans/pf_r7_generation8_bounded_infra_restart.md`
- `docs/agents/discuss/2026-09-15_2113_pf-r7-generation8-bounded-infra-restart.md`
- `docs/agents/reviews/2026-09-15_2105_pfr7-g7-infra-relaxation-review.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/live/verdict.json`
- `.cursor/rules/sim-lifecycle.mdc`
- `.cursor/rules/debug-evidence.mdc`
