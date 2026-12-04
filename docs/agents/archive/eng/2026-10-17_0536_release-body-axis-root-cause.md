# 2026-10-17 -- Release body-axis mismatch

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn made progress through bounded instrumentation and native failure reproduction. Current clean product remains 8e3d44e5; no runtime or product edit this turn. Offline source-hashed audit identifies a concrete simulation geometry defect: measured second-box body +X is long axis (size 0.494434 x 0.315719 x 0.217497 m, pickup yaw 1.570856), while physical STL +Y is long axis (0.35 x 0.53 x 0.22 m, observed pre-attach yaw 0). Difference is 90.003409 degrees. The v2 controller calls handle_vacuum_command_v2 without physical_relation. The adapter defaults it to None; SimVacuumBackend then uses planning_box_pose directly as the physical model pose. This erases the body-axis registration and also conflates measured and physical centers.

At observed release yaw -1.57093, the physical mesh extends to world X -2.244983; the measured box at the same center/desired orientation extends only to -2.137861, a 107.122 mm discrepancy. All 143 first-message contact positions lie outside the measured box bounds. This directly explains why the certified measured representation can miss the observed physical collision. Actual new entity starts at the requested XY, so a 47 mm initial spawn translation is ruled out for this run. Exact decomposition of final 47.329 mm drift into contact forces remains unavailable; do not claim force measurements.

Repair direction: freeze a separate simulation-only physical tool-to-model relation at attachment; preserve measured attachment, dimensions and response for MoveIt and prior. Fail closed if the physical identity/pose cannot be established, rather than assigning measured body axes to a mesh model. Existing architecture explicitly permits physics-only GT follow and forbids GT in planning. Add behavioral coverage through the actual v2 controller/adapter/backend path with non-square box and 90-degree axis mismatch; existing backend-only injected-physical-relation test did not cover missing node wiring. Then rerun the original scenario with unchanged safety policy. Earlier unscored successful cycles do not certify this missing registration invariant. Formal gates and performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/release_geometry_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/release_geometry_audit01/result.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/scripts/vacuum_controller_node.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/attachment_frame_adapters.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/vacuum_backend.py`
- `docs/architecture/privilege_boundary.md`
