# 2026-09-21 -- j2 missed goal from sim servo lag, panel did not open

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Box 1 cartesian lift kept the fixed suction panel tool-down. Transit IK then chose a 180 deg wrist-flip joint goal. Time-parameterization commanded j2 at the scaled 0.471 rad/s limit on the reverse from -2.375 to -1.081. Open-loop JTC plus j2 damping/friction 40 and P=0.8 left j2 0.786 rad short; only that joint missed. Gazebo has no panel open-joint and strips panel ODE collision, so the panel did not "open" the suitcase. FCL panel-container contact is the mixed abort FK.

## Pointers

- `docs/status/evidence/motion_occ/2026-09-21_1638/dumps/trial_01_PLACE_PLAN_transit/segments.jsonl`
- `docs/status/evidence/motion_occ/2026-09-21_1638/dumps/boundaries/0021_transit.json`
- `src/elfin_description/urdf/S20.urdf.xacro` (j2 `damping=40` `friction=40`)
- `src/elfin_control/config/elfin_controllers_sim.yaml` (`open_loop_control`, `goal_time: 5.0`)
- `src/luggage_description/urdf/suction_panel_mount.urdf.xacro` (fixed `suction_panel_joint`)
- `src/luggage_gazebo/config/place_only_profile.yaml` (same goal-time freeze at 0.3 scale)
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
