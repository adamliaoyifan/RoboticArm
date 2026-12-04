# 2026-09-14 -- Bottom-right Livox corner is the ICP anchor

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Table-patch matching now keeps `CORNER` labels only on the bottom-right hull cluster (Livox's clearest corner, weight 400). Other occupancy corners are demoted to edges. The reported residual is that BR cluster centroid, 10.2 mm before and 8.9 mm after a translation-only ICP (2.3 mm, yaw locked). URDF was not written.

## Pointers

- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xacro/table_icp/`
