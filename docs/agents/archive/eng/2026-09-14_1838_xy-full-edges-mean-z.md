# 2026-09-14 -- Planar full-table + edges XY ICP, mean-z Livox TF

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Re-solved `elfin_base_link <- livox` with planar XY ICP on all cropped table Livox vs all cropped D555 depth, then the same on labeled edges, then `tz` from Livox vs camera mean height. Folded `T_new = T_delta @ T_old` into the adapter while keeping the CAD pocket and CC600 camera vs EOF. After URDF replay (no extra ICP): hull min-corner 0.92 mm, bottom/right NN 0.34 / 0.44 mm, table plane gap 1.19 mm.

## Changed

- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
- `src/luggage_description/luggage_description/livox_d555_align.py`
- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_description/config/eef_mount_adapter.yaml.example`
- `src/luggage_description/config/backups/20260914_br_corner_and_sides/`
- `src/luggage_description/test/test_livox_urdf.py`
- `src/luggage_description/test/test_d555_d435_mount.py`

## Verification

- `python3 -m unittest` on table-patch ICP, calib export, Livox URDF, D555 mount, and Livox/D555 align: 42 passed.
- Offline dump of `record_site_pendant_20260911_220406` through the new xacro (no ROS graph, no Gazebo).

## Pointers

- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_full_edges/`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_full_edges_urdf/features/corners/xy.png`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_full_edges_urdf/features/edges/xy.png`
- `docs/status/evidence/livox_d555_xy_full_edges_20260914/`
