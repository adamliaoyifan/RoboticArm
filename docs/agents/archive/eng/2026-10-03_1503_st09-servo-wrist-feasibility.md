# 2026-10-03 -- ST09 servo time-law and q5 gate feasibility

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The proposed order is feasible on the current S20: certify the PushServoJ
grid after resample, then gate wrist branches with `min_k |q5 - kπ|`.
`elfin_joint5` is the wrist singularity coordinate because the S20 wrist
axis triple product equals `-sin(q5)`. The sent 20 ms sequence is not yet
the rest-to-rest knots: `execute_servo_j_path` can still densify and
retime after `fjt_to_servo_j_deg`.

## Pointers

- `src/elfin_description/urdf/S20.urdf.xacro`
- `src/luggage_planning/luggage_planning/trajectory_timing.py`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/servo_j.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/huayan_interface.py`
