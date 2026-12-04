# 2026-09-14 -- Seat CAD groove on T_icp Livox

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Locked `elfin_base_link <- livox` to frozen corners+edges ICP (`T_icp`)
and kept the CAD square pocket as mounter-to-Livox. Solved
`EOF -> mounter` so both constraints close. Camera vs EOF is unchanged.
White-corner residual in the new dump is 4.7 mm.

## Changed

- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`

## Verification

- `python3 -m pytest src/luggage_description/test/test_livox_d555_align.py src/luggage_perception/test/eval/test_table_patch_icp.py src/luggage_description/test/test_livox_urdf.py src/luggage_description/test/test_d555_d435_mount.py src/luggage_description/test/test_handeye_layer3.py -q`: 32 passed.
- Offline dump `record_site_pendant_20260911_220406_icp_cad`.

## Pointers

- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_icp_cad/tf_tree.txt`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_icp_cad/fused/livox_in_elfin_base_link.ply`
- `docs/status/evidence/livox_d555_cad_on_icp_livox_20260914/seat.json`
