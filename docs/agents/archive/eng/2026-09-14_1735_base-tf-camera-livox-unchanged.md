# 2026-09-14 -- Camera vs Livox base TF after seating

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Compared with the original 09-11 URDF, `elfin_base_link <- camera optical`
and `elfin_base_link <- livox_frame` are unchanged (<0.001 mm). Compared
with the frozen edge/corner ICP pose, only Livox moved back (~9.1 mm /
2.43 deg). Adapter and CAD pocket numbers changed but cancel. Overlap
looks worse because that ICP 4x4 is eval-only.

## Pointers

- `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`
- `/home/adamliao/work/robotarm_bags/calib_out/record_site_pendant_20260911_220406_eof_mounter/tf_tree.txt`
