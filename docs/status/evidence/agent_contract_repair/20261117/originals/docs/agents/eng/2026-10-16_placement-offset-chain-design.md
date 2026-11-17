# 2026-10-16 -- Placement-driven grasp offset chain clarification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design clarification only; no implementation or runtime validation performed.
Keep the desired box placement fixed and search feasible measured grasp
transforms G = T_box_tcp. Evaluate rigid tool geometry in a private copy of
the verified occupancy/scene snapshot; do not mutate shared OCC or scene.
Compose place TCP as T_world_container * T_container_box_goal * G and pick
TCP as T_world_box_pick * G. The same box-local grasp must bind both ends;
world-axis offsets cannot be copied between differently oriented boxes.
Use full tool geometry, clearance margins, and insertion/withdrawal sweeps.
Rigid collision filtering does not certify arm IK, self collision, a complete
path, or timing. Actual attachment must be checked and used for final planning.
Template boxes support hypothetical precomputation only; measured dimensions,
contact feasibility, frame identities and snapshot freshness gate adoption.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/eef_sensor_frames.md`
- `src/luggage_planning/luggage_planning/pick_frame_contracts.py`
- `src/luggage_planning/luggage_planning/typed_driver_adapter.py`
