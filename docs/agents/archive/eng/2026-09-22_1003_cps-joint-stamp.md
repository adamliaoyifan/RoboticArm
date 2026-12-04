# 2026-09-22 -- CPS joint stamps: RPC time, not encoder time

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Huayan `HRIF_ReadActJointPos` / `ReadActACS` returns six angles and no
measurement clock. `/joint_states` can be stamped at host RPC completion
(`cps_telemetry` already does). That is not encoder capture time. The live
executor still stamps with publish `now()`.

## Pointers

- `third_party/huayan_python_sdk/CPS.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/cps_telemetry_node.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/trajectory_executor_node.py`
- `docs/architecture/motion_compensation.md`
