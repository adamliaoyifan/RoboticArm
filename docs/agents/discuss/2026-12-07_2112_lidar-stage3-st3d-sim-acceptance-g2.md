# 2026-12-07 -- LIDAR-STAGE3 ST-3D g2: independent build_stage3_02 + G3-B (2x) + G3-C 3-box closed loop & data collection

- status: superseded
- superseded_by: 2026-12-07_2225_lidar-stage3-st3d-sim-acceptance-g3.md
- to_role: test
- to_agent: cursor
- to_model: grok-4.7
- kind: integration
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3D
- depends_on: ST-3B
- revision: c5f9f6ce019e85ac1903944059ec2292fa17e95d
- generation: 2
- plan_revision: 97f6683e7874eb6846072667ba6d40e4016277fb
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 21:12 -- cursor/gemini-4-neon

After ST-3B gen 3 passes Reviewer: run independent production build_stage3_02, check_install, check_hot_path, Release test_lidar_frontend, pytest, exclusive Gazebo G3-B (2x: obs_lidar_cpp_v2_03/04) and G3-C (three_box_lidar_cpp_01), collecting per-bucket self_mask hop latency and full T0-T2 evidence.

## Pointers

- `docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md`
- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`

## Open

- After ST-3B gen 3 passes Reviewer: run independent production build_stage3_02, check_install, check_hot_path, Release test_lidar_frontend, pytest, exclusive Gazebo G3-B (2x: obs_lidar_cpp_v2_03/04) and G3-C (three_box_lidar_cpp_01), collecting per-bucket self_mask hop latency and full T0-T2 evidence.

## Claim -- test/cursor -- 2026-12-07 21:23 -- cursor/grok-4.7

- started_at: 2026-12-07T21:23:14+08:00
- claimed_generation: 2
- claimed_plan_revision: 97f6683e7874eb6846072667ba6d40e4016277fb
- claimed_dependencies: ST-3B=3

## Result -- test/cursor -- 2026-12-07 21:43 -- cursor/grok-4.7

- outcome: blocked
- completed_at: 2026-12-07T21:43:13+08:00
- summary: G3-B is 1/2. Both surveys pass latency (same-shard e2e p90 27.5/29 ms, >=1500 self-mask hop p99 5/4 ms). obs_lidar_cpp_v2_03 fails iz=0 wall/post-only: interior floor cells (5,70) log-odds 0.036 and (6,76) log-odds 0.442. Tight coverage missed on run 03 only and does not block Phase C. G3-C was not started. Residuals empty after both teardowns.
- evidence: docs/status/evidence/lidar_stage3_20261207/st3d_g2/summary.md
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_03/
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_04/

