# FAST-LIO2 Overlay Integration (`scripts/fast_lio/`)

FAST-LIO2 lives in a persistent **isolated ROS 2 overlay workspace** at
`third_party/fast_lio_ws/` (protected from the main workspace build graph by
`third_party/COLCON_IGNORE`) so `FAST_LIO` and `livox_ros_driver2` never
pollute `elfin_humble_ws/src` or the main `colcon` build.

## Architectural Boundary

- **FAST-LIO2 interior OCC** (`crop_and_bin_interior_occ.py`): fast real-time
  surface occupancy visualization (`occupied / unknown` only, `has_free_space=false`).
- **Placement / Collision authoritative map**: remains the ray-casting
  `uld_occ_observer` (`occupied / free / unknown`), fed by `FkDeskew` with
  Route E (`mid360_origin.xacro` 4.19 deg measured optical seat) and opt-in
  IMU Tier 1 (`lidar_imu_tier1`, 5 deg/s on 25 ms slices).
- **Dynamic ceiling contract**: all scripts here read `floor_z_container`,
  `ceiling_z_container` (2.117 m CAD roof underside on `scene_tf_site_20261210.yaml`
  and `scene_tf_deploy_update.yaml`), inner dimensions, chamfer, and container
  TF from `--scene-tf` via `luggage_description.scene_tf_config_utils`.

## Quick Usage

0. (Re)build the persistent overlay under `third_party/fast_lio_ws/`:
   ```bash
   bash scripts/fast_lio/build_overlay.sh
   ```
1. Run FAST-LIO2 mapping from the overlay workspace:
   ```bash
   source scripts/setup/env.sh
   source third_party/fast_lio_ws/install/local_setup.bash
   ros2 run fast_lio fastlio_mapping --ros-args --params-file scripts/fast_lio/mid360_fastlio.yaml
   ```
2. Replay a Livox bag into FAST-LIO2 (in a second terminal with the same overlay sourced):
   ```bash
   source scripts/setup/env.sh
   source third_party/fast_lio_ws/install/local_setup.bash
   /usr/bin/python3 scripts/fast_lio/play_bag_to_fastlio.py \
     --bag /home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk8 --rate 0.5
   ```
3. Classify and bin the resulting `scans.pcd` against any active `scene_tf` YAML:
   ```bash
   source scripts/setup/env.sh
   /usr/bin/python3 scripts/fast_lio/crop_and_bin_interior_occ.py \
     --pcd docs/status/evidence/fast_lio_jerk8/20261210/scans.pcd \
     --input-frame camera_init \
     --bag /home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk8 \
     --scene-tf src/luggage_description/config/scene_tf_site_20261210.yaml \
     --resolution 0.01 \
     --out-dir docs/status/evidence/fast_lio_jerk8/20261210_ceiling2117
   ```
