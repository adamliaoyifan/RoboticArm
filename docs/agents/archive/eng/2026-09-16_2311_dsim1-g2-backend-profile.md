# 2026-09-16 -- DSIM-1 generation 2 backend/profile

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-1
- base_revision: 0127b87a47943e9229eac357fa919887cebdbdca
- started_at: 2026-09-16T23:11:10+08:00
- completed_at: 2026-09-16T23:28:00+08:00

## Summary

DSIM-1 generation 2 passed on `6339e00`. The sim camera ROS boundary is now colour plus colour-aligned 16UC1 depth at 640x360 / 15 Hz with a 0.26 m near clip; the camera PointCloudPacked bridge is gone.

## Requirement

- Close DS1-C0 through DS1-C5 on a clean `0127b87a` descendant. Simulation chain only; launch owns the dependency graph.

## Changed

- `src/luggage_gazebo/launch/sim_world.launch.py`
- `src/luggage_gazebo/scripts/depth_image_republisher.py`
- `src/luggage_gazebo/scripts/camera_info_alias.py`
- `src/luggage_gazebo/luggage_gazebo/depth_image_adapter.py`
- `src/luggage_description/urdf/realsense_d435.urdf.xacro`
- `src/luggage_description/config/realsense_d435.yaml`
- focused tests and `scripts/dsim_rgbd_checkpoint.py`

## Verification

- `python3 -m pytest -q src/luggage_description/test src/luggage_gazebo/test`: 281 passed, 3 skipped.
- DS1-C5: colour 14.767 Hz, adapted depth 15.133 Hz, four-product identity 0.998, runtime K exact HB-1, no camera-native PointCloud2 publisher.

## Result

- pass at `6339e00c5bdd7bf3a5ec22b2a0e70490a04c18cb`.

## Pointers

- `docs/agents/discuss/2026-09-16_2259_d555-sim-dsim1-g2-backend-profile.md`
- `docs/status/evidence/d555_sim_depth/dsim1_20260916_2311/`
- worktree: `/home/adamliao/work/elfin_humble_ws_dsim1`
