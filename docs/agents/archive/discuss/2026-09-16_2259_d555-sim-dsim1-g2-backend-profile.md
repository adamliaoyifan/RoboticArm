# 2026-09-16 -- DSIM-1 generation 2 backend/profile dispatch

- status: done
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: subtask
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-1
- depends_on: none
- revision: 0127b87a47943e9229eac357fa919887cebdbdca
- generation: 2
- plan_revision: 02e8afdab9eda85e8dc50837ee58b911c4d8251a
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-09-16 22:59 -- codex/gpt-5

Direct user dispatch to cursor/grok-4.6. Supersedes held DSIM-1 generation 1. Base is exact commit 0127b87a47943e9229eac357fa919887cebdbdca; do not copy dirty primary-workspace files into the satellite worktree. Plan remains docs/plans/d555_sim_depth_pipeline_execution.md at 02e8afdab9eda85e8dc50837ee58b911c4d8251a plus the 2026-09-16 user clarification in the DSIM-1 thread: DSIM-1/2/3 are simulation-chain changes only, with no hardware launch, calibration, deployed TF, or physical D555 behavior changes. Launch owns the simulation dependency graph; Gazebo, bridges, adapters, static transforms, and required simulation publishers must be launched once from launch wiring, not started or fetched ad hoc from downstream runtime/helper/probe code. Execute DS1-C0 through DS1-C5: clean intake, baseline/consumer inventory, removal of active camera-cloud ROS boundary, 640x360 at 15 Hz D555 canonical profile, adapter boundary tests, and 30-second runtime graph/timing/CameraInfo checkpoint. Record evidence under docs/status/evidence/d555_sim_depth/dsim1_<timestamp>/, commit, and close the thread end to end.

## Pointers

- `docs/plans/d555_sim_depth_pipeline_execution.md`
- `docs/agents/discuss/2026-09-09_1522_d555-sim-dsim1-backend-profile.md`
- `docs/agents/reviews/2026-09-16_2248_dsim1-takeover-plan.md`

## Open

- Execute DSIM-1 generation 2 for D555 sim backend/profile on an isolated worktree from 0127b87a; close DS1-C0 through DS1-C5 end to end.

## Claim -- eng/cursor -- 2026-09-16 23:11 -- cursor/grok-4.6

- started_at: 2026-09-16T23:11:10+08:00
- claimed_generation: 2
- claimed_plan_revision: 02e8afdab9eda85e8dc50837ee58b911c4d8251a
- claimed_dependencies: none

## Result -- eng/cursor -- 2026-09-16 23:27 -- cursor/grok-4.6

- outcome: pass
- completed_at: 2026-09-16T23:27:48+08:00
- revision: 6339e00c5bdd7bf3a5ec22b2a0e70490a04c18cb
- tests: description+gazebo 281 passed 3 skipped; adapter/livox/mount/filter focused pass; C5 14.8/15.1 Hz identity 0.998 K exact no camera-cloud pub
- summary: DS1-C0 through DS1-C5 passed on 6339e00: camera PointCloudPacked bridge removed, 640x360 at 15 Hz with 0.26 m near clip, runtime K matches HB-1, both CameraInfo products present.
- evidence: docs/status/evidence/d555_sim_depth/dsim1_20260916_2311/

