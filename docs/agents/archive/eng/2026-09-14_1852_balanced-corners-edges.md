# 2026-09-14 -- Balance Livox corner vs edge ICP mass

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Raised each Livox corner weight to `n_edge / n_corner` (~10.8) so corner mass equals edge mass in the planar feature ICP. Corners match corners and edges match edges. After folding into URDF (no extra ICP): BR residual 2.15 mm (was 7.47 mm); bottom/right NN 0.35 / 0.42 mm.

## Changed

- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_description/config/eef_mount_adapter.yaml.example`
- `src/luggage_description/config/backups/20260914_xy_full_edges_mean_z/`
- `src/luggage_description/test/test_livox_urdf.py`
- `src/luggage_description/test/test_d555_d435_mount.py`

## Verification

- `python3 -m unittest` on table-patch ICP, calib export, Livox URDF, D555 mount, and Livox/D555 align: 44 passed.
- Offline dump of `record_site_pendant_20260911_220406` through the new xacro (no ROS graph, no Gazebo).

## Pointers

- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_balanced_urdf/features/corners/xy.png`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xy_balanced_urdf/features/edges/xy.png`
- `docs/status/evidence/livox_d555_xy_balanced_corners_20260914/`
