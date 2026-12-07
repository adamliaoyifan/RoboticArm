# 2026-12-07 -- LIDAR-STAGE3 ST-3C (gen 2): prevent benign unmatched receipts from failing direct lidar_evidence

- status: open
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

