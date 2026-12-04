# 2026-09-14 -- Corner-only table ICP

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

ICP now uses only the bottom-right corner clusters (51 Livox / 27 camera voxels after downsample). Interior and edge points are excluded. On `record_site_pendant_20260911_220406` the BR residual fell from 10.2 mm to 2.3 mm with a 9.5 mm translation and yaw locked. URDF was not written.

## Pointers

- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xacro/table_icp/`
