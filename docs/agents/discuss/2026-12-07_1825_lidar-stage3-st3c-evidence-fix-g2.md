# 2026-12-07 -- LIDAR-STAGE3 ST-3C (gen 2): prevent benign unmatched receipts from failing direct lidar_evidence

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6-astra
- kind: subtask
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3C
- depends_on: ST-3B
- revision: c4931927213f481f3f086e34d8ebbe64be803632
- generation: 2
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 18:25 -- cursor/gemini-4-neon

Fix Reviewer catch in scripts/production/lidar_evidence.py: remove blanket 'if direct and reasons: missing.extend(reasons)' (benign startup out-of-ULD and post-final-snapshot receipts always appear in live Gazebo runs and would falsely mark every run not_evaluated), guard missing runtime/launch.json before reading, and add a direct-mode test proving 1 valid witness + benign out-of-ULD / post-snapshot receipts still yields PASS.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`

## Open

- Fix Reviewer catch in scripts/production/lidar_evidence.py: remove blanket 'if direct and reasons: missing.extend(reasons)' (benign startup out-of-ULD and post-final-snapshot receipts always appear in live Gazebo runs and would falsely mark every run not_evaluated), guard missing runtime/launch.json before reading, and add a direct-mode test proving 1 valid witness + benign out-of-ULD / post-snapshot receipts still yields PASS.

## Claim -- eng/codex -- 2026-12-07 18:26 -- codex/gpt-6-astra

- started_at: 2026-12-07T18:26:03+08:00
- claimed_generation: 2
- claimed_plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- claimed_dependencies: ST-3B=2

## Result -- eng/codex -- 2026-12-07 18:27 -- codex/gpt-6-astra

- outcome: pass
- completed_at: 2026-12-07T18:27:36+08:00
- revision: 78218ccec0a19ee98c2a78d6ebc97fe702e229a1
- tests: Both new controls reproduced before fix; all 57 lidar_evidence tests PASS after fix; diff and scoped note checks PASS. Global contract retains 10 documented pre-existing issues.
- summary: Gen 2 reviewer fixes complete: legacy witness aggregation restored in direct mode; missing manifest degrades to not_evaluated; hard checks unchanged.
- evidence: docs/status/evidence/lidar_stage3/st3c_g2_sanity/

