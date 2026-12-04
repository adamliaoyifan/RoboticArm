# 2026-09-29 -- frame-contract-baseline

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: FRAME-CONTRACT-20260929
- subtask: BASELINE
- depends_on: none
- revision: c07fe95c6fb26c09ef339ee4ebe6f5e574a8048f
- generation: 1
- plan_revision: 4cd91a6
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-09-29 15:25 -- codex/gpt-6

Implement the user-requested interface inventory, strict offline checks and comparison cases under docs/plans/frame_contract_baseline.md; preserve live behavior and report migration incomplete.

## Pointers

- `docs/plans/frame_contract_baseline.md`

## Open

- Implement the user-requested interface inventory, strict offline checks and comparison cases under docs/plans/frame_contract_baseline.md; preserve live behavior and report migration incomplete.

## Claim -- eng/codex -- 2026-09-29 15:26 -- codex/gpt-6

- started_at: 2026-09-29T15:26:17+08:00
- claimed_generation: 1
- claimed_plan_revision: 4cd91a6
- claimed_dependencies: none

## Reply -- eng/codex -- 2026-09-29 15:40 -- codex/gpt-6

Environment observation: first baseline run preserved at
`docs/status/evidence/frame_contracts/baseline/` has 49/50 cases passing;
the original scene-helper import requires `ament_index_python`, available at
`/opt/ros/humble/lib/python3.10/site-packages` but absent from the initial shell.
Use `source /opt/ros/humble/setup.bash` before the plan commands. This is an
environment bootstrap, not removal/relaxation of a case or a runtime migration.
No ROS process is started. New validator/transform modules use only stdlib.
## Result -- eng/codex -- 2026-09-29 15:52 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-09-29T15:52:42+08:00
- revision: 89b7a0032b84844522d38bbb419693a5705f415a
- tests: 50/50 offline cases and 15/15 tests pass; migration gate expected exit 2 with 24 pending; global agent docs have 11 pre-existing issues (see evidence summary).
- summary: Delivered staged v2 inventory, strict reusable checks and offline oracles; live adoption remains pending.
- evidence: docs/status/evidence/frame_contracts/summary.md
- evidence: docs/status/evidence/frame_contracts/baseline-final/manifest.json
- evidence: docs/status/evidence/frame_contracts/migration-final/summary.json

