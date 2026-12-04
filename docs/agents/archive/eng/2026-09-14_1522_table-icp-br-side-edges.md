# 2026-09-14 -- BR corner plus bottom and right edges in ICP

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Table ICP now matches three channels only: the bottom-right corner, the bottom edge (Livox bottom to D555 bottom), and the right edge (Livox right to D555 right). Other edges stay out. On `record_site_pendant_20260911_220406` the BR residual is 10.2 mm to 3.6 mm with 2.43 deg yaw; the Livox bottom-to-camera bottom AABB gap shrank from 9.9 mm to 1.4 mm. URDF was not written.

## Pointers

- `src/luggage_perception/luggage_perception/eval/table_patch_icp.py`
- `src/luggage_perception/scripts/table_patch_icp.py`
- `src/luggage_perception/test/eval/test_table_patch_icp.py`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_xacro/table_icp/`
