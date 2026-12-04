# 2026-09-21 -- Place release is vacuum-off then cartesian retreat; wrist flip is inbound yaw

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Intended place finish is descend, `VacuumCommand(false)`, then cartesian `retreat` at the same slot yaw. Box 1 never reached that: abort on inbound `transit` while still attached. The 180 deg j5 flip is not required for post-place lift. Staging used pick-yaw tool-down `[0,1,0,0]` (yaw π); transit/slot used yaw 0 `[1,0,0,0]`. IK treated that equivalent-box yaw as a wrist-flip joint goal. URDF panel has no open joint; "open" here is vacuum detach.

## Pointers

- `src/luggage_gazebo/scripts/place_smoke_driver.py` (descend → vacuum off → retreat)
- `src/luggage_planning/luggage_planning/waypoint_generator.py` (pick_yaw vs slot_yaw)
- `docs/status/evidence/motion_occ/2026-09-21_1638/dumps/trial_01_PLACE_PLAN_transit/slot.json`
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
