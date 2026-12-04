# 2026-09-14 -- Adapter and mid360_mount realize frozen Livox TF

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Confirmed the live `suction_panel → eef_mount_adapter` and
`eef_mount_adapter → mid360_mount_frame` pair already realizes
`elfin_base_link → livox_frame = T_livox_to_camera * T_before` at bag stamp
`1789135452968955822`. The mount solve recovers the CAD square pocket; do
not restack the 2026-09-11 ICP mount on the new adapter. Added a unit test
and stored the bag `T_base_adapter_before` in the frozen YAML.

## Changed

- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `src/luggage_description/test/test_livox_d555_align.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`

## Verification

- `python3 -m pytest src/luggage_description/test/test_livox_d555_align.py src/luggage_perception/test/eval/test_table_patch_icp.py src/luggage_description/test/test_livox_urdf.py src/luggage_description/test/test_d555_d435_mount.py src/luggage_description/test/test_handeye_layer3.py -q`: 31 passed.

## Pointers

- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `docs/status/evidence/livox_d555_urdf_fold_20260914/bag_pose_before_after.json`
- `src/luggage_description/config/backups/20260914_livox_pocket_adapter/`
