# 2026-09-14 -- Lock balanced Livox TF and EEF tree

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Locked `elfin_base_link <- livox_frame` to frozen table-ICP revision `2026-09-14_xy_balanced_corners_edges`. Re-solved `suction_panel -> eef_mount_adapter` so CAD pocket plus 47 mm optical still seats Livox on the mounter. Live xacro already matches that tree within 0.45 µm; flange CAD and Layer-3 camera vs panel are unchanged.

## Pointers

- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `src/luggage_description/config/eef_mount_adapter_origin.xacro`
- `src/luggage_description/luggage_description/livox_d555_align.py`
- `docs/status/evidence/livox_d555_xy_balanced_corners_20260914/locked_tree.json`
- `docs/status/evidence/livox_d555_xy_balanced_corners_20260914/tf_tree.txt`
