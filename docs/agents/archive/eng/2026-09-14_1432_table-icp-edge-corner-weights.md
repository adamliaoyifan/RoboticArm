# 2026-09-14 -- Edge/corner-weighted table ICP

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Replaced uniform table ICP with occupancy+hull edge/corner features (weights 1 / 12 / 60). The visible table-corner residual improved from 7.8 mm to 3.2 mm; the previous interior-dominated 2.6 cm shift is gone. URDF was not written.

## Pointers

- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xacro/table_icp/`
- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
