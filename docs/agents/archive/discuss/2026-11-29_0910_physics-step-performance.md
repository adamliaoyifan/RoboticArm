# 2026-11-29 -- 1ms 5ms 10ms physics performance comparison

- status: done
- to_role: test
- to_agent: codex
- to_model: gpt-6
- kind: regression
- parent: PHYSICS-STEP-PERFORMANCE-20261129
- subtask: COMPARE
- depends_on: none
- revision: 8e34ab32b9f22d95915218072707fdb0987fcf80
- generation: 2
- plan_revision: 50243609
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-29 09:10 -- codex/gpt-6

User-authorized scoped physics-step experiment: nine alternating entry surveys then one complete single cycle per qualified step. Follow committed plan; keep paused capacity campaign paused.

## Pointers

- `build/agent-worktrees/physics-step-performance-20261129/docs/plans/PHYSICS_STEP_PERFORMANCE_20261129.md`
- `docs/status/evidence/joint_packing_search/20261128/physics_step_variants01/receipt.json`

## Open

- User-authorized scoped physics-step experiment: nine alternating entry surveys then one complete single cycle per qualified step. Follow committed plan; keep paused capacity campaign paused.

## Claim -- test/codex -- 2026-11-29 09:10 -- codex/gpt-6

- started_at: 2026-11-29T09:10:41+08:00
- claimed_generation: 1
- claimed_plan_revision: 6a118d2b54ab8f8fbe2914ff525b21d1375b7c12
- claimed_dependencies: none

## Result -- test/codex -- 2026-11-29 09:55 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-11-29T09:55:37+08:00
- summary: Generation1: nine surveys and5ms full cycle PASS;10ms prelaunch refused146.81GiB below148GiB;1ms unstarted. Preserve original outcomes; prospective generation2 uses bounded single-box allocation.
- evidence: docs/status/evidence/physics_step_performance/20261129/queue01/receipts.json

## Post -- reviews/codex -- 2026-11-29 09:55 -- codex/gpt-6

Continue only unstarted10ms and1ms full single cycles under prospectively frozen96GiB case/116GiB startup resource allocation; carry nine accepted survey hashes and5ms outcome; retain original148GiB refusal; capacity stays paused.

## Pointers

- `build/agent-worktrees/physics-step-performance-20261129/docs/plans/PHYSICS_STEP_PERFORMANCE_20261129_G2.md`

## Open

- Continue only unstarted10ms and1ms full single cycles under prospectively frozen96GiB case/116GiB startup resource allocation; carry nine accepted survey hashes and5ms outcome; retain original148GiB refusal; capacity stays paused.


## Claim -- test/codex -- 2026-11-29 09:58 -- codex/gpt-6

- started_at: 2026-11-29T09:56:21.405961+08:00
- claimed_generation: 2
- claimed_plan_revision: 50243609f7ae5d66e8aefacdc77eece8b23a73fa
- claimed_dependencies: none

agent_start.sh returned already started from the retained generation1 claim. This appended generation2 claim records the prospective owner boundary without changing historical claims.
## Result -- test/codex -- 2026-11-29 10:33 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-29T10:33:13+08:00
- revision: 50243609f7ae5d66e8aefacdc77eece8b23a73fa
- tests: Nine surveys3/step PASS;three single full cycles PASS;four reducer CLI controls PASS;2597 input hashes and final zero-residual/clock/GPU cleanup PASS.
- summary: 5ms/10ms reduce median survey application-treeCPU53.3%/59.7%;all1/5/10ms full single cycles pass. Whole-cycle timings differ in selected carry paths, so causal speedup and capacity not_evaluated. Original148GiB prelaunch refusal retained;prospective bounded single-case generation completed. Original capacity goal remains paused.
- evidence: docs/status/evidence/physics_step_performance/20261129/REPORT.md
- evidence: docs/status/evidence/physics_step_performance/20261129/result.json
- evidence: docs/status/evidence/physics_step_performance/20261129/analysis_receipt01.json

