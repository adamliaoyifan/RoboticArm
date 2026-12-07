# 2026-12-07 -- LIDAR-STAGE3 ST-3B: modular C++ LiDAR frontend, Livox tag/velocity gate, and 1ms FK deskew

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6-astra
- kind: subtask
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3B
- depends_on: ST-3A
- revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- generation: 1
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 16:53 -- cursor/gemini-4-neon

Implement ROS-free C++ lidar_admission_and_filter and lidar_fk_deskew (1ms FK bucket, mask-before-transform, <=25ms adaptive slicing to t_mid, Livox tag/min-range filter, loose velocity veto, optional structure_terminal), wire into observer_self_mask_node, and pass G3-A C++ gtest accuracy/perf/fail-closed suite.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/reviews/2026-12-07_1700_stage3-lidar-cpp-frontend-dispatch.md`

## Open

- Implement ROS-free C++ lidar_admission_and_filter and lidar_fk_deskew (1ms FK bucket, mask-before-transform, <=25ms adaptive slicing to t_mid, Livox tag/min-range filter, loose velocity veto, optional structure_terminal), wire into observer_self_mask_node, and pass G3-A C++ gtest accuracy/perf/fail-closed suite.

## Claim -- eng/codex -- 2026-12-07 16:58 -- codex/gpt-6-astra

- started_at: 2026-12-07T16:58:51+08:00
- claimed_generation: 1
- claimed_plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- claimed_dependencies: ST-3A=1

## Result -- eng/codex -- 2026-12-07 17:18 -- codex/gpt-6-astra

- outcome: pass
- completed_at: 2026-12-07T17:18:05+08:00
- revision: 68bbddda0e55556146139592b97ffed6153dafe2
- tests: 7 C++ tests; 12 ROS tests; source-bound ROS retest 1 pass; mean 0.680078 ms p99 0.693129 ms; residual p99 0.138271 mm; max origin 3.1008 mm
- summary: G3-A native accuracy, mask, latency and refusal gates pass; legacy and direct ROS wiring pass. Broader Python suite has 20 failures documented separately; Wave 2 untouched.
- evidence: docs/status/evidence/lidar_stage3_20261207/st3b/summary.md

