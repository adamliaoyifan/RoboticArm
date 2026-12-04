# 2026-10-07 -- Event-driven occupancy validity

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

A confirmed occupancy snapshot stays admissible after the age window. The acquisition stamp stays the sensor time. Return, pickup spawn, grasp, and planning do not clear it. Placing or removing a box, a disturbance, a manual cargo edit, or a container-pose change marks the snapshot unconfirmed until a new observation. A contradictory column height is still `MAP_HASH_CONFLICT`. Thirty-eight focused tests passed. The online two-box gate was not run.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/map_revalidation.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/luggage_perception/cargo_view_integration.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `/tmp/elfin-st09-converge-i/docs/architecture/motion_generation_convergence.md`
