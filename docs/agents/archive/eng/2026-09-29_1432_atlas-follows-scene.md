# 2026-09-29 -- Atlas follows the scene file

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Placement, motion, the trajectory selector, and the motion-occ driver now pick the reachability atlas from the active scene file. `scene_tf.yaml.example` selects `data/reachability_atlas`. `scene_tf_deploy.yaml` selects `data/reachability_atlas_deploy`. An explicit `atlas_runtime_config` still overrides that match. `test_atlas_runtime.py`: 24 passed.

## Pointers

- `src/luggage_planning/luggage_planning/atlas_runtime.py`
- `docs/architecture/placement.md`
