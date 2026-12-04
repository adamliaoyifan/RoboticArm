# 2026-09-22 -- Orin perception execution plan (look-then-move)

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Locked the Orin/laptop split, mapped-raw 15 Hz YOLO path, stamp-keyed rings,
and DetectLuggage-at-image-stamp. Execution is launch and measurement first;
a 5 s camera horizon is optional and not required for pick.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `src/luggage_planning/launch/hardware_pick.launch.py`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/cps_telemetry_node.py`
