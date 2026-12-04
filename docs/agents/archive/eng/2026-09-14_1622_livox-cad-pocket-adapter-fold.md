# 2026-09-14 -- Fold Livox table ICP into adapter, restore CAD pocket

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Restored Mid-360 seating to the CAD square pocket on the mounter and folded
the frozen `elfin_base_link` table ICP into `suction_panel -> eef_mount_adapter`.
Camera Layer 3 was re-expressed so `T_end_optical` stays the CC600 hand-eye
result. Adapter moved 25.9 mm / 3.78 deg; pocket xyz/rpy is again
`0.022 0.103 0.038` / `0 pi/2 pi/2`.

## Changed

- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_description/config/eef_mount_adapter.yaml.example`
- `src/luggage_description/luggage_description/livox_d555_align.py`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`

## Verification

- `python3 -m pytest src/luggage_description/test/test_livox_urdf.py src/luggage_description/test/test_livox_d555_align.py src/luggage_description/test/test_d555_d435_mount.py src/luggage_description/test/test_handeye_layer3.py src/luggage_perception/test/eval/test_table_patch_icp.py src/luggage_perception/test/eval/test_lidar_camera_calib_export.py -q`: 35 passed.

## Pointers

- `src/luggage_description/config/backups/20260914_livox_pocket_adapter/`
- `docs/status/evidence/livox_d555_urdf_fold_20260914/fold.json`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
