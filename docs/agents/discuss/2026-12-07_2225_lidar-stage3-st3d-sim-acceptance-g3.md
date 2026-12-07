# 2026-12-07 -- LIDAR-STAGE3 ST-3D g3 (Option A): StructureTerminal floor calib + G3-B (2x) + G3-C 3-box closed loop

- status: open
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

