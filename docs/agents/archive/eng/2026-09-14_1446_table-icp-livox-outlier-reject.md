# 2026-09-14 -- Reject out-of-range Livox before table ICP

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Table-patch ICP now drops Livox that is far from D555 depth, outside the camera XY hull, statistically isolated, or in a disconnected XY component that does not overlap the camera hull. On `record_site_pendant_20260911_220406` this removed the left out-of-range blob (1840 / 5921 points). The visible 桌角 residual is ~4 cm because Livox coverage starts at `x≈0.28 m` and does not form that camera corner; the earlier ~8 mm figure was a false match against the blob. URDF was not written.

## Pointers

- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xacro/table_icp/`
