# 2026-09-29 -- Mid-360 in reachability collision

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Reachability sampling now treats a tool-down pose as unreachable when the Mid-360 housing intersects the container. The suction panel, adapter, and D555 already had MoveIt collision bodies. The deploy atlases were resampled with `tool_down_tolerance` 0; empty-load reachable cells went from 341 to 340. The sampling simulation was stopped. The simulation-cell atlases were not rebuilt.

## Pointers

- `src/luggage_description/urdf/eef_sensor_mount.urdf.xacro`
- `src/luggage_description/scripts/gazebo_urdf_utils.py`
- `src/luggage_planning/data/reachability_atlas_deploy/`
- `docs/architecture/eef_sensor_frames.md`
