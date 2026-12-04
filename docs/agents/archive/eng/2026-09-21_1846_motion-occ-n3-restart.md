# 2026-09-21 -- MOTION-OCC n=3 restart after stop_sim

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Stopped the Gazebo stack (`stop_sim.sh`: no launch, residual 0) and reran exclusive `scripts/motion_occ_place_path_run.sh --n 3 --sequence-ids carryon,standard,large` to `docs/status/evidence/motion_occ/2026-09-21_1838`. `place_ok=1/3`. Box 0 (carryon) completed descend → vacuum detach → cartesian retreat (`err_xy=0.011`, `err_z=-0.005`, inside inner box) then `place_exit` ExecuteTrajectory `-4`. Inbound `transit` still planned a wrist flip (`j5` 1.570→4.707, `Δ=3.14`) after yaw-fold; lift/insert/descend/retreat held `j5`. Trials 1–2 never picked: leftover `place_exit` from a colliding start (`MoveGroup -2`). Joint ring on trial 0 is 2001 samples / 20.0 s. Teardown residual 0. Wrist-flip gate `|Δj5|<0.5` failed. MOTION-OCC stays open.

## Pointers

- `docs/status/evidence/motion_occ/2026-09-21_1838/`
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
- `scripts/motion_occ_place_path_run.sh`
