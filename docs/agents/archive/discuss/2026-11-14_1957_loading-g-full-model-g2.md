# 2026-11-14 -- loading-g-full-model-g2

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: integration
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-FULL-MODEL
- depends_on: G-ATOMIC-SOURCE
- revision: 0cb162490bff651b2d68572f33522f1336e9f84c
- generation: 2
- plan_revision: 0cb162490bff651b2d68572f33522f1336e9f84c
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 19:57 -- codex/gpt-6

Requalify complete G floor/floor/stack after proven atomic source repair, with full actual model and capture.

## Pointers

- `docs/plans/LOADING_G_FULL_MODEL_G2_20261114.md`

## Open

- Requalify complete G floor/floor/stack after proven atomic source repair, with full actual model and capture.

## Claim -- eng/codex -- 2026-11-14 19:57 -- codex/gpt-6

- started_at: 2026-11-14T19:57:19+08:00
- claimed_generation: 2
- claimed_plan_revision: 0cb162490bff651b2d68572f33522f1336e9f84c
- claimed_dependencies: G-ATOMIC-SOURCE=1

## Result -- eng/codex -- 2026-11-14 20:09 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-11-14T20:09:49+08:00
- revision: HEAD
- tests: Frozen G release completed; dense page8 expired; zero-time two-update eviction reproduced; source/hash/teardown pass
- summary: Generation2 incomplete after release: live token loses its generation during paging. Repair bounded pinned retention before generation3.
- evidence: docs/status/evidence/loading_tolerance_go/20261114/g_full_model_02/REPORT.md

