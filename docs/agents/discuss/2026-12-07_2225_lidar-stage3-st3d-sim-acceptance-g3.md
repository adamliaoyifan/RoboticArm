# 2026-12-07 -- LIDAR-STAGE3 ST-3D g3 (Option A): StructureTerminal floor calib + G3-B (2x) + G3-C 3-box closed loop

- status: done
- to_role: test
- to_agent: cursor
- to_model: grok-4.7
- kind: integration
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3D
- depends_on: ST-3B
- revision: 5cafefe3774bbe07ab69e10cd7cbe8b8c9d78517
- generation: 3
- plan_revision: 97f6683e7874eb6846072667ba6d40e4016277fb
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 22:25 -- cursor/gemini-4-neon

Option A with grok-4.7 xhigh: reuse build_stage3_02 (unchanged sources), run exclusive Gazebo G3-B (2x: obs_lidar_cpp_v2_05/06) and G3-C (three_box_lidar_cpp_01) with input_profile_stage3_lidar_structure.yaml (C++ StructureTerminal empirical floor plane), verifying zero interior iz=0 floor cells, structure_terminal labeling active, e2e/self_mask compute latency, and full 6-part G3-C data collection.

## Pointers

- `docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/input_profile_stage3_lidar_structure.yaml`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/sim_floor_structure_calib_stage3.json`

## Open

- Option A with grok-4.7 xhigh: reuse build_stage3_02 (unchanged sources), run exclusive Gazebo G3-B (2x: obs_lidar_cpp_v2_05/06) and G3-C (three_box_lidar_cpp_01) with input_profile_stage3_lidar_structure.yaml (C++ StructureTerminal empirical floor plane), verifying zero interior iz=0 floor cells, structure_terminal labeling active, e2e/self_mask compute latency, and full 6-part G3-C data collection.

## Claim -- test/cursor -- 2026-12-07 22:28 -- cursor/grok-4.7

- started_at: 2026-12-07T22:28:09+08:00
- claimed_generation: 3
- claimed_plan_revision: 97f6683e7874eb6846072667ba6d40e4016277fb
- claimed_dependencies: ST-3B=3

## Result -- test/cursor -- 2026-12-07 23:00 -- cursor/grok-4.7

- outcome: pass
- completed_at: 2026-12-07T23:00:32+08:00
- revision: 1916d2065149a05ecf97ebfa56445b2edd72dd0f
- tests: obs_lidar_cpp_v2_05 and obs_lidar_cpp_v2_06 ENTRY_SURVEY_COMPLETE with interior iz=0 empty; three_box_lidar_cpp_01 INCOMPLETE at box 2 DETECT_NO_CLOUD after box 1 placed
- summary: G3-B 2/2 empty-floor bars pass (interior iz=0 = 0, structure_terminal active, e2e within 25/50/80). Run 06 >=1500 compute p90/p99 4.0/4.6 ms; run 05 that bucket n=0. G3-C placed box 1 and stopped at box 2 on empty YOLO / DETECT_NO_CLOUD; same-shard e2e p99 43 ms; placed-box top occupancy held.
- evidence: docs/status/evidence/lidar_stage3_20261207/st3d_g3/summary.md
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_05
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_06
- evidence: docs/status/evidence/five_box_mixed_closed_loop/20261207/three_box_lidar_cpp_01

