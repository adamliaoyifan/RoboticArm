# 2026-09-27 -- Deploy-scene reachability atlas

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Sampled collision-aware reachability seeds for `scene_tf_deploy.yaml` into a separate atlas directory and runtime yaml. Planning selects that set with `atlas_runtime_config` together with the deploy scene file. The sampling simulation and its bridges were stopped afterward. A motion-occ launch that started as that teardown finished was left running. `test_atlas_runtime.py` passed, 19 tests.

## Pointers

- `src/luggage_planning/data/reachability_atlas_deploy/`
- `src/luggage_planning/config/atlas_runtime_deploy.yaml`
- `src/luggage_description/config/scene_tf_deploy.yaml`
- `scripts/build_reachability_atlas_humble.py`
- `docs/status/evidence/motion_occ/2026-09-27_trajsel_n3_v2/lifecycle.jsonl`
