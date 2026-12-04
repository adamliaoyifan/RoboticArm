# 2026-09-14 -- Seat CAD groove under original Mid-360

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Held the original Mid-360 pose vs `suction_panel` fixed and moved
`eef_mount_adapter` (~29.9 mm / 4.49 deg) so the CAD square pocket sits
under that Livox. Camera Layer 3 was re-expressed; `T_end_optical` is
unchanged. Frozen table ICP is eval-only again (`applied_to_urdf: false`).

## Changed

- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_description/config/mid360_origin.xacro`
- `src/luggage_description/config/camera_mount_origin.xacro`
- `src/luggage_description/config/eef_mount_adapter.yaml.example`
- `src/luggage_description/luggage_description/livox_d555_align.py`
- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`

## Verification

- `python3 -m pytest src/luggage_description/test/test_livox_d555_align.py src/luggage_perception/test/eval/test_table_patch_icp.py src/luggage_description/test/test_livox_urdf.py src/luggage_description/test/test_d555_d435_mount.py src/luggage_description/test/test_handeye_layer3.py -q`: 32 passed.

## Pointers

- `docs/status/evidence/livox_d555_seat_cad_on_original_livox_20260914/seat.json`
- `src/luggage_description/config/backups/20260914_livox_pocket_adapter/`
