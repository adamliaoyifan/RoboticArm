# 2026-09-14 -- Project Livox and D555 via EOF-panel-adapter

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Re-dumped the pendant bag through `elfin_base_link -> elfin_end_link -> suction_panel -> eef_mount_adapter -> camera/livox` using the current T_icp+CAD xacro. Wrote fused Livox and D555 depth in `elfin_base_link`, then labeled BR corners and bottom/right edges as separate overlays without a second ICP. White-table hull residual is 4.7 mm; labeled BR residual is 7.7 mm; bottom/right NN gaps are 0.4 mm / 1.2 mm.

## Changed

- `src/luggage_perception/luggage_perception/eval/bag_tf.py`
- `src/luggage_perception/luggage_perception/eval/lidar_camera_calib_export.py`
- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/export_lidar_camera_calib.py`
- `src/luggage_perception/test/eval/test_lidar_camera_calib_export.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`

## Verification

- `python3 -m unittest src/luggage_perception/test/eval/test_table_patch_icp.py src/luggage_perception/test/eval/test_lidar_camera_calib_export.py`: 20 passed.
- Offline dump of `record_site_pendant_20260911_220406` (no ROS graph, no Gazebo).

## Pointers

- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_chain_features/`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_chain_features/features/corners/overlay.html`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_chain_features/features/edges/overlay.html`
- `docs/status/evidence/livox_d555_chain_features_20260914/`
