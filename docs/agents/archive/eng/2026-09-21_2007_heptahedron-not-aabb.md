# 2026-09-21 -- Container usable space is the 7-face hull

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Remaining product/eval paths that treated the container as an enclosing AABB cuboid now use the scene_tf seven-face hull. Voxel occupancy, occupancy sweep, insertion corridor Y, and pack-eval utilization denominators clip to that hull; invalid or missing hull identity fails closed instead of synthesizing a cuboid.

## Pointers

- `docs/architecture/container_geometry.md`
- `docs/architecture/real_scenario.md` (`RS-26` closed)
- `src/luggage_perception/luggage_perception/cargo_volume_mapper.py`
- `src/luggage_planning/luggage_planning/occupancy_place_paths.py`
- `src/luggage_packing/luggage_packing/insertion_corridor.py`
- `src/luggage_gazebo/scripts/pack_eval_driver.py`
