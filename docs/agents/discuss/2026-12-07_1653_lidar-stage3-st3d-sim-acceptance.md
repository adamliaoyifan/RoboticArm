# 2026-12-07 -- LIDAR-STAGE3 ST-3D: exclusive Gazebo G3-B pure-LiDAR V2 (2x) and G3-C 3-box closed loop

- status: superseded
- superseded_by: 2026-12-07_2112_lidar-stage3-st3d-sim-acceptance-g2.md
- to_role: test
- to_agent: cursor
- to_model: grok-4.7
- kind: integration
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3D
- depends_on: TEST-3C
- revision: 361d30ecf8098561bbf192d8fbfa3311da3acb32
- generation: 1
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 16:53 -- cursor/gemini-4-neon

After Reviewer approves ST-3C: execute exclusive Gazebo G3-B pure-LiDAR V2 entry survey (2x) and G3-C pure-LiDAR three-box closed loop with full T0-T2 evidence and clean teardown.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/reviews/2026-12-07_1700_stage3-lidar-cpp-frontend-dispatch.md`

## Open

- After Reviewer approves ST-3C: execute exclusive Gazebo G3-B pure-LiDAR V2 entry survey (2x) and G3-C pure-LiDAR three-box closed loop with full T0-T2 evidence and clean teardown.

## Claim -- test/cursor -- 2026-12-07 18:44 -- cursor/grok-4.7

- started_at: 2026-12-07T18:44:18+08:00
- claimed_generation: 1
- claimed_plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- claimed_dependencies: TEST-3C=1

## Result -- test/cursor -- 2026-12-07 18:55 -- cursor/grok-4.7

- outcome: blocked
- completed_at: 2026-12-07T18:55:51+08:00
- summary: G3-B is 1/2. obs_lidar_cpp_v2_01 passes every bar. obs_lidar_cpp_v2_02 fails same-shard e2e p90 54 ms (limit 50), final unknown 10600 (limit 10000), and doorway-top unknown 1721 (limit 1500). G3-C was not started. Residuals empty after both teardowns.
- evidence: docs/status/evidence/lidar_stage3_20261207/st3d/summary.md
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_01/
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_02/

