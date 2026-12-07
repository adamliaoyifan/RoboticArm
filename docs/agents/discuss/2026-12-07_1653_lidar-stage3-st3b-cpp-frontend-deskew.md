# 2026-12-07 -- LIDAR-STAGE3 ST-3B: modular C++ LiDAR frontend, Livox tag/velocity gate, and 1ms FK deskew

- status: open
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

