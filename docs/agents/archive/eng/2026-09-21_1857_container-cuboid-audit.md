# 2026-09-21 -- Container interior still cuboid in some programs

- role: eng
- agent: cursor-grok-4.6
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Audit of remaining cuboid interior usage. Humble placement and cargo-map
already clip to the scene_tf seven-face hull. Occupancy place-paths, insertion
corridors, EMS/bin-packer, the reachability-atlas sampler, and the known-scene
inner box still treat usable space as the AABB `inner_size`.

## Pointers

- `docs/architecture/container_geometry.md`
- `src/luggage_description/luggage_description/container_geometry.py`
- `src/luggage_planning/luggage_planning/occupancy_place_paths.py`
- `src/luggage_packing/luggage_packing/insertion_corridor.py`
- `src/luggage_packing/luggage_packing/ems.py`
- `src/luggage_perception/luggage_perception/known_scene_point_filter.py`
