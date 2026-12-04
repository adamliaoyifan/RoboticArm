# 2026-09-29 -- Atlas identity fail-closed

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The simulation atlas cell now fail-closes unless the live scene-file hash and the live `robot_description` hash match the atlas. Placement returns `ATLAS_IDENTITY_UNVERIFIED` instead of hard-rejecting or re-ranking from an unverified grid. The four sim atlases were rebuilt against the running Mid-360 URDF (`urdf_hash` `85e96b56debd30d8469f7d5a8131d32c`, scene `b40c85ae6eb2eabc47d7da2ffb23b72c`). Cell fingerprints matched the 2026-09-24 grids; the old stamp `22d89cfef83030fd300e58f65574a218` did not match the live URDF. The sim stack was stopped after the build.

## Pointers

- `src/luggage_planning/config/atlas_runtime.yaml`
- `src/luggage_planning/luggage_planning/atlas_runtime.py`
- `src/luggage_planning/data/reachability_atlas/`
- `docs/architecture/placement.md`
- `docs/architecture/container_geometry.md`
