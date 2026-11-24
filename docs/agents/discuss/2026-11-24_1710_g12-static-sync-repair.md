# 2026-11-24 -- g12-static-sync-repair

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: integration
- parent: PACKING-SEARCH-20261119
- subtask: G12-STATIC-SYNC
- depends_on: G12-ASSETS
- revision: 7eea58c144cf14d96d11678fb1f996428256a777
- generation: 1
- plan_revision: 7eea58c144cf14d96d11678fb1f996428256a777
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-24 17:10 -- codex/gpt-6

Repair measured static scene startup race with bounded single-flight sync, real responsive probe, batched owned diff, shared RPC deadlines and timing; verify installed native controls/rehearsal then issue new frozen read-only Claude campaign.

## Pointers

- `docs/status/evidence/g12_static_sync_repair/20261124/PLAN.md`

## Open

- Repair measured static scene startup race with bounded single-flight sync, real responsive probe, batched owned diff, shared RPC deadlines and timing; verify installed native controls/rehearsal then issue new frozen read-only Claude campaign.

## Claim -- eng/codex -- 2026-11-24 17:11 -- codex/gpt-6

- started_at: 2026-11-24T17:11:16+08:00
- claimed_generation: 1
- claimed_plan_revision: 7eea58c144cf14d96d11678fb1f996428256a777
- claimed_dependencies: G12-ASSETS=1

## Result -- eng/codex -- 2026-11-24 17:35 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-24T17:35:31+08:00
- revision: 9dd98262d096fbe8a83dfc2fc3a9d96952c860dc
- tests: 15-package build; install291; regression455 first attempt; installed changed59+owner36; fresh native13; owner42+5 RPC; native static6; CLI22; STARTUP_READY33.40s/score0/complete/zero residuals
- summary: Runtime347f0f9b3 bounds static sync to one30s verified owned diff inside45s readiness; discovery/reply share deadline, readonly probe retries, uncertain writes never resubmitted. Freeze6971 bundle d5f539d5; scoped independent prior findings reuse plus fresh current tests; fresh-build static observer inventory difference disclosed. Dispatcher release ready; product/P1/capacity not_evaluated, previous startup INCOMPLETE preserved.
- evidence: docs/status/evidence/g12_static_sync_repair/20261124

