# 2026-09-14 -- Freeze Livox-D555 table ICP

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Kept the offline Livox CustomMsg / D555 dump path and froze the accepted
BR-corner plus side-edge table ICP (`T_livox_to_camera` in `elfin_base_link`)
as eval-only defaults. Did not write `mid360_origin.xacro`.

## Changed

- `src/luggage_perception/luggage_perception/eval/bag_mcap_source.py`
- `src/luggage_perception/luggage_perception/eval/bag_tf.py`
- `src/luggage_perception/luggage_perception/eval/lidar_camera_calib_export.py`
- `src/luggage_perception/scripts/export_lidar_camera_calib.py`
- `src/luggage_perception/test/eval/test_lidar_camera_calib_export.py`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`

## Verification

- `python3 -m pytest src/luggage_perception/test/eval/test_bag_mcap_source.py src/luggage_perception/test/eval/test_lidar_camera_calib_export.py src/luggage_perception/test/eval/test_table_patch_icp.py -q`: 25 passed.

## Pointers

- `3bf21ddfa317a4dbb36c86fba0e44030e585ddff` dump
- `874b4bdb38c16b771975718fe424c431c080d178` frozen ICP
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
