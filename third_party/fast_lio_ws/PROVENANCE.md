# `third_party/fast_lio_ws/` Provenance

This isolated ROS 2 overlay workspace was migrated from `/tmp/fast_lio_ws` on
2026-12-10 so FAST-LIO2 builds and installs persistently under `third_party/`
without polluting `elfin_humble_ws/src` (protected by `third_party/COLCON_IGNORE`).

## Included Packages

1. `src/FAST_LIO/`
   - Upstream: `https://github.com/Ericsii/FAST_LIO_ROS2.git` (`ros2` branch)
   - Upstream commit: `2fffc570a25d0df172720bac034fbdb6a13d2162` (2025-11-17)
   - Retained third-party header library: `include/ikd-Tree/` and `include/IKFoM_toolkit/`
   - Local patches kept from `/tmp/fast_lio_ws`:
     - `CMakeLists.txt` & `package.xml`: drop unused `pcl_ros` dependency, add `tf2_ros`, prepend `/opt/ros/humble/include/fastcdr`.
     - `src/laserMapping.cpp`: re-enable `pcd_save_en` full-map save at shutdown (`PCD/scans.pcd`), use `KeepLast(50)` reliable QoS for Livox `CustomMsg` and `KeepLast(2000)` reliable QoS for `/livox/imu`.
   - Omitted upstream demo media & runtime outputs to keep git clean: `.git/`, `.gitmodules`, `doc/` (~128 MB GIFs/PDFs), `PCD/scans.pcd` (archived at `docs/status/evidence/fast_lio_jerk8/20261210/scans.pcd`), and generated `Log/*.{csv,txt}`.
2. `src/livox_ros_driver2/`
   - Minimal local `rosidl` message package (`CustomMsg.msg`, `CustomPoint.msg`) matching Livox ROS driver 2 so `FAST_LIO` compiles and reads custom scans without installing the full driver into `elfin_humble_ws/src`.

## Rebuild

Run from the main workspace root:

```bash
bash scripts/fast_lio/build_overlay.sh
```

Do not copy `build/`, `install/`, or `log/` by filesystem rename across paths, as
CMake `ROOT_DIR` (`-DROOT_DIR=...`) and `ament` setup scripts embed absolute paths.
