# 2026-09-14 -- Livox/D555 world-frame dump, table-corner check

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Replayed `record_site_pendant_20260911_220406` offline with current Layer-3 camera and ICP Mid-360 xacro mounts, wrote D555 depth and Livox clouds in `elfin_base_link` and `world`, and the white table corner coincides at about 6–14 mm (plane gap 3 mm).

## Pointers

- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xacro/`
- `src/luggage_perception/scripts/export_lidar_camera_calib.py`
- `src/luggage_perception/luggage_perception/eval/lidar_camera_calib_export.py`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_perception/test/eval/test_lidar_camera_calib_export.py`
