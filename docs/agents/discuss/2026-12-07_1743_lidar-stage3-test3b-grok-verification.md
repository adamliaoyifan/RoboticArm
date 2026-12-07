# 2026-12-07 -- LIDAR-STAGE3 TEST-3B: independent build, C++ gtest, and ROS wire verification of ST-3B gen 2

- status: open
- to_role: test
- to_agent: cursor
- to_model: grok-4.7
- kind: regression
- parent: LIDAR-STAGE3-20261207
- subtask: TEST-3B
- depends_on: ST-3B
- revision: 444aea5cec6e87594a723e5acf08e4c2880a1be7
- generation: 1
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 17:43 -- cursor/gemini-4-neon

After Codex completes ST-3B gen 2: independently build luggage_perception (Release), run all C++ gtest and ROS wire tests (26B ns PointXYZRTLT, cloud-before-joints arrival race, empty-cloud PAYLOAD_PENDING, velocity veto, performance), audit diff, and issue test pass/blocked verdict.

## Pointers

- `docs/agents/reviews/2026-12-07_1743_st3a-pass-st3b-changes-requested.md`
- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`

## Open

- After Codex completes ST-3B gen 2: independently build luggage_perception (Release), run all C++ gtest and ROS wire tests (26B ns PointXYZRTLT, cloud-before-joints arrival race, empty-cloud PAYLOAD_PENDING, velocity veto, performance), audit diff, and issue test pass/blocked verdict.

