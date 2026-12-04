# 2026-10-07 -- Route scene contract

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Certification now rebuilds carrying and unloaded scenes from the request surface, so an unloaded edge build cannot change the carrying check. Occupied columns stay on both load states. Their XY is container-local, their tops are the map heights above `floor_z_container` 0.53 m, and the world transform is applied before `frame_id=world`. On that scene the −10 cm witness and the control pose both certify in about 0.19 s. `GOAL_STATE_INVALID` is unchanged.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/moveit_state_validity.py`
- `/tmp/elfin-st09-converge-i/tests/st09_parallel/I/test_route_scene_isolation.py`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_scene_contract_budget_20261007/cases.json`
- `docs/agents/reviews/2026-10-07_0846_st09-route-scene-isolation-review.md`
