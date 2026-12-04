# 2026-09-14 -- Project Mid-360 and D555 via EOF-mounter TF

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Re-dumped the pendant bag with the seated CAD URDF, projecting Livox and
D555 depth through `elfin_end_link -> eef_mount_adapter ->` each sensor.
Wrote `tf_tree.txt` and `elfin_base_link` PLYs. Table-corner residual in
base is 6.0 mm (`coincide_table_corner` true).

## Changed

- `src/luggage_perception/luggage_perception/eval/bag_tf.py`
- `src/luggage_perception/luggage_perception/eval/lidar_camera_calib_export.py`
- `src/luggage_perception/scripts/export_lidar_camera_calib.py`
- `src/luggage_perception/test/eval/test_lidar_camera_calib_export.py`

## Verification

- `python3 -m pytest src/luggage_perception/test/eval/test_lidar_camera_calib_export.py -q`: 7 passed.
- Offline dump of `record_site_pendant_20260911_220406` (no ROS graph).

## Pointers

- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_eof_mounter/tf_tree.txt`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_eof_mounter/fused/livox_in_elfin_base_link.ply`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_eof_mounter/fused/camera_depth_in_elfin_base_link.ply`
- `docs/status/evidence/livox_d555_eof_mounter_replay_20260914/`
