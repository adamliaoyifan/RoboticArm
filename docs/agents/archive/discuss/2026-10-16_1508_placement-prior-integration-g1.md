# 2026-10-16 -- Placement prior native and end-to-end evaluation G1

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: integration
- parent: PLACEMENT-PRIOR-20261016
- subtask: INTEGRATION
- depends_on: CORE
- revision: a920f4bd
- generation: 1
- plan_revision: ee9ea9f32a337433eca8a51a76c7dc50ff07298c
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-16 15:08 -- codex/gpt-6

Same owner/worktree as CORE; use its committed clean runtime. Preserve exact inputs and failures, rehearse startup before scoring, serialize simulations, no physical hardware execution. Measure exposed planning latency and cold total/CPU overhead separately. Missing coverage is not_evaluated, never success.

## Pointers

- `docs/plans/placement_prior_g1.md`

## Open

- After CORE passes, complete native recovery, real-cell plan-only integration, simulation placement and paired performance evaluation F1-F3 under pinned plan.

