# 2026-12-07 -- LIDAR-STAGE3 ST-3C: unified map_observer/pick_observe launches, drop Python lidar hop, dual-mode lidar_evidence

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6-astra
- kind: subtask
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3C
- depends_on: ST-3B
- revision: 444aea5cec6e87594a723e5acf08e4c2880a1be7
- generation: 1
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 16:53 -- cursor/gemini-4-neon

After Reviewer approves ST-3A/ST-3B: extract map_observer.launch.py and pick_observe.launch.py, wire operation_launch.py and hardware_packing_launch.py without observer_lidar_node.py, update lidar_evidence.py (2-cloud + legacy 3-cloud) and check_install.py, rebuild production install and pass G3-A.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/reviews/2026-12-07_1700_stage3-lidar-cpp-frontend-dispatch.md`

## Open

- After Reviewer approves ST-3A/ST-3B: extract map_observer.launch.py and pick_observe.launch.py, wire operation_launch.py and hardware_packing_launch.py without observer_lidar_node.py, update lidar_evidence.py (2-cloud + legacy 3-cloud) and check_install.py, rebuild production install and pass G3-A.

## Claim -- eng/codex -- 2026-12-07 18:16 -- codex/gpt-6-astra

- started_at: 2026-12-07T18:16:45+08:00
- claimed_generation: 1
- claimed_plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- claimed_dependencies: ST-3B=2

