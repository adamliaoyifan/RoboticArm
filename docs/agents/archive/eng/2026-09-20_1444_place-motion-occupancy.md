# 2026-09-20 -- Place motion must read occupancy

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Encoded the product rule that every place-motion planner (cartesian, OMPL,
or later search) must query cargo occupancy at the request hash/revision,
generate multiple occupancy-checked paths, and select by cost with
dimension, safety, and efficiency terms. Humble `motion_executor` remains
occupancy-blind (`RS-27`). No planner code in this note.

## Requirement

- All place-motion algorithms consider occupancy at that scene.
- Search or other methods generate multiple paths.
- A path selector chooses by cost: dimension, safety, efficiency.
- Fail closed if no collision-free occupancy-aware path; do not relabel
  as `BIN_FULL`.

## Changed

- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
- `docs/architecture/README.md`
- `docs/architecture/container_geometry.md`
- `.cursor/rules/placement.mdc`
- `.cursor/rules/real-scenario.mdc`
- `.cursor/rules/container-geometry.mdc`
- `.cursor/rules/debug-evidence.mdc`

## Verification

- `git diff --check`
- `scripts/check_agent_contract.sh`

## Result

- Architecture and rules updated. `RS-27` catalogued. MOTION-OCC plan
  written (`docs/plans/motion_occ_occupancy_aware_place_paths.md`); not
  dispatched until committed. OCC-1 A1 still not pass.

## Pointers

- `docs/architecture/placement.md` Place motion through occupancy
- `docs/architecture/real_scenario.md` `RS-27`
- `docs/plans/motion_occ_occupancy_aware_place_paths.md`
- `docs/agents/discuss/2026-09-20_1202_occ1-cargo-map-integrate.md`
- `docs/status/evidence/cargo_map_integrate/2026-09-20_1405/`
