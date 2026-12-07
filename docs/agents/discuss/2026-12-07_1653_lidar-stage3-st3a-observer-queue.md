# 2026-12-07 -- LIDAR-STAGE3 ST-3A: configurable uld_occ_observer ingress and worker queue capacity

- status: open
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

