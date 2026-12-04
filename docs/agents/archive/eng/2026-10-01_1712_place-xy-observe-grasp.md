# 2026-10-01 -- 0.354 m is frozen observe-time grasp, not CoM drift

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- base_revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- started_at: 2026-10-01T17:10:00+08:00
- completed_at: n/a

## Summary

The 0.354 m place XY error is the v2 grasp frozen at pickup_observe
(detection stamp), not suitcase CoM or post-release drift. YAML FK of
that grasp at the live descend TCP predicts err_xy 0.363 m and err_z
-0.475 m versus measured 0.354 / -0.471.

## Requirement

Explain the 0.354 m offset and whether box-center / CoM causes place
drift.

## Changed

- none

## Verification

- Loafbrr small STL AABB is catalog-centered; vertex-mean dxy to AABB
  center is 0.066 m, not 0.354 m. Spawn link origin is AABB center.
  Pickup SDF is `static=true`, so the model does not drop under ODE.
- Rehearsal-30 err_xy is bitwise identical at 0 mm and 50 mm gap; gz z
  tracks TCP by 0.645 m. That is a locked follow pose, not a fall.
- ST09 typed vacuum uses `detection_record_from_box` plus tool TF at
  the detection stamp (`resolve_tool(stamp_ns)`).
- FK `pickup_observe`: camera ~`[-1.04, 0.00]`, suction_contact
  `[-0.986, -0.216]` (0.217 m from spawn). Composing that grasp onto
  descend TCP `[1.00516, -0.53496, 0.82932]` yields predicted gz
  `~[0.985, -0.897, 0.179]`, err_xy 0.363 m, dz vs TCP -0.650 m.

## Result

- blocked: place TCP is on the slot; the gz box is held at the
  observe-time suction-to-box offset. Fix is freeze grasp at attach
  contact, not detection stamp. Not done in this turn.

## Pointers

- `/tmp/elfin-st09-g3/src/luggage_planning/scripts/vacuum_controller_node.py`
- `/tmp/elfin-st09-g3/src/luggage_description/config/robot_poses.yaml.example`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-30/`
