# 2026-11-12 -- Archive completed/retired docs and delete matching evidence

- role: eng
- agent: cursor
- model: opus-5
- cli: cursor
- status: done

## Summary

Archived category-2 completed/retired plans (D555 calibration, YOLO closed-loop,
platform-free/PF generation stack, early ROS 2 migration) and category-4
outdated-as-current indexes (2026-09 CONTEXT, Orin YOLO dual-machine hardware
notes) into `docs/archive/`. Rewrote active `docs/CONTEXT.md`,
`docs/README.md`, `docs/plans/README.md`, `docs/status/README.md`, and
`docs/hardware/README.md` to the joint-operation route. Deleted matching
evidence trees under `docs/status/evidence/` (~54 MB). Did not archive OCC /
frame-migration plans, OPEN.md rows, or unfinished side tracks.

## Pointers

- `docs/archive/README.md`
- `docs/CONTEXT.md`
- `docs/plans/README.md`
- `docs/hardware/README.md`
- Deleted evidence roots: `d555_bringup`, `d555_handeye`, `d555_*`,
  `livox_d555_*`, `height_support`, `yolo_two_class_window`,
  `segmenter_ingest_dump_freeze`
