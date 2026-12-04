# 2026-10-17 -- Historical geometry acquisition wiring and rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Product commit db15d43d exposes existing spawner box_catalog_config through sim_world launch, with spawn-only provenance documented. Gazebo package build, installed launch --show-args and diff check pass. Frozen original catalog copied into evidence, seed 0/yaw 1.5708/inch20 selected; no catalog data enters planner/perception. One exclusive non-scored acquisition-only rehearsal reaches scene/service readiness with one clock publisher, then fails SPAWN_FAILED before detection/pick: current isolated suitcase_visual.SIZE_TIERS has no [0.35,0.53,0.22] mesh tier. Original baseline has INCH_SIZE_TIERS support; current branch does not. Exact logs/trial/config preserved, diagnosis saved, owned stack torn down and domain 7 empty. No measured candidate or functional/performance success claimed. Next restore and offline-verify the historical sized mesh support before any rerun, retaining actual mesh rather than substituting a primitive or another catalog box. Goal remains active.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_geometry_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/original_geometry_acquisition01/diagnosis.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/launch/sim_world.launch.py`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
