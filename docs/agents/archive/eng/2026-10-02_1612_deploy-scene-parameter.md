# 2026-10-02 -- Named scene parameter for hardware pick

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Hardware pick now selects `scene_tf`, `scene_tf_deploy`, or a future scene stem, and the reachability atlas follows that file's hash. `deployment_ws` still has no place-action implementation.

## Pointers

- `src/luggage_planning/launch/hardware_pick.launch.py`
- `src/luggage_description/luggage_description/scene_tf_config_utils.py`
- `src/luggage_planning/luggage_planning/atlas_runtime.py`
- `deployment_ws/scripts/hardware_pick.sh`
