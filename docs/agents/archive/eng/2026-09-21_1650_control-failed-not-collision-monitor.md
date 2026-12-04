# 2026-09-21 -- CONTROL_FAILED is j2 goal tolerance, not MoveIt collision abort

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Box 1 transit abort on `2026-09-21_1638` is `GOAL_TOLERANCE_VIOLATED` on `elfin_joint2` (0.786 rad error vs 0.30 rad goal, 5.01 s past `goal_time`). MoveIt did not stop the first execute for collision. After abort, FCL reports `suction_panel` and attached `pickup_box` vs `airport_container_real`; that mixed-joint pose is a consequence of j2 lag, not a packed-box hover. Retry then returns `INVALID_MOTION_PLAN` from a colliding start. Mid-path contact time is not in the dump (`joint_ring` is already frozen).

## Pointers

- `docs/status/evidence/motion_occ/2026-09-21_1638/launch.log` (lines 730-736, 740-778)
- `docs/status/evidence/motion_occ/2026-09-21_1638/dumps/boundaries/0021_transit.json`
- `docs/status/evidence/motion_occ/2026-09-21_1638/dumps/boundaries/0022_transit.json`
- `src/elfin_control/config/elfin_controllers_sim.yaml`
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
