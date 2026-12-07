# 2026-12-07 -- LIDAR-STAGE3 ST-3A: configurable uld_occ_observer ingress and worker queue capacity

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6-astra
- kind: subtask
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3A
- depends_on: none
- revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- generation: 1
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 16:53 -- cursor/gemini-4-neon

Implement configurable ObservationIngress and ObservationWorker queue capacities (default 2 preserving S1/G3 tests, ROS params ingress_queue_capacity/worker_queue_capacity up to 64) with C++ unit tests and STATIC build check.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/reviews/2026-12-07_1700_stage3-lidar-cpp-frontend-dispatch.md`

## Open

- Implement configurable ObservationIngress and ObservationWorker queue capacities (default 2 preserving S1/G3 tests, ROS params ingress_queue_capacity/worker_queue_capacity up to 64) with C++ unit tests and STATIC build check.

## Claim -- eng/codex -- 2026-12-07 16:54 -- codex/gpt-6-astra

- started_at: 2026-12-07T16:54:51+08:00
- claimed_generation: 1
- claimed_plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- claimed_dependencies: none

## Result -- eng/codex -- 2026-12-07 16:58 -- codex/gpt-6-astra

- outcome: pass
- completed_at: 2026-12-07T16:58:51+08:00
- revision: 8d2b39917377b57bf7a8cfe53cf0d5203f83fc06
- tests: 15 runnable ctests pass; 4 missing historical fixture tests unavailable; clock_sites=4
- summary: Configurable queues 1..64; defaults and STATIC preserved; historical fixture exclusions documented.
- evidence: docs/status/evidence/lidar_stage3_20261207/st3a/summary.md

