# 2026-10-16 -- Observation execution improves 3D coverage, prior remains rejected

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Runtime d0047a6f, non-scored attempts depth_bootstrap04/05/06. First failed
startup: gz_ros2_control requested URDF without response, readiness timeout
60s; no driver. Second reached graph readiness but rejected offline_ik_proposal
provenance before motion. Corrected evidence-only SIM fixture to accepted
synthetic_fixture source while retaining generation_method=offline_ik_proposal,
synthetic calibration and path_certified=false; same schema validator passes.
Neither failure consumed a functional/scored sample.

Third run executed normal certified observation/return motions and integrated
three actual depth acquisitions. Unknown voxel ratio ends at 0.39754 versus
0.98751 at previous downward pose. Prior nevertheless returns NO_VALID_GRASP,
8.2804s, zero choices; 24 recorded candidate verdicts COLLISION. Its 2D surface
has 1170 unknown / 30 free columns, despite substantial measured free volume.
Source mechanism: surface_map_2d requires no unknown active voxel in a column
to mark it free; prior builds full-height blockers for unknown columns. Next
audit read-only 3D occupancy snapshot/query contract and required swept-space
coverage, preserving unknown-space refusal and OCC ownership. Do not mark 2D
unknown columns free based on partial observations.

Exact CDR, bag, depth/TF replay and diagnostics preserved. Acquisition-only
stops before pickup; no complete functional pick/place or performance acceptance.
All own sim processes stopped; dedicated-domain scan returned empty. No source
changes this turn. CORE and goal remain active/incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_bootstrap04/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap05/cycle/depth_bootstrap.json`
- `docs/status/evidence/placement_prior/g1/observation_ik01/sim_fixture_validation.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/cycle/depth_bootstrap.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/prior_diagnosis.json`
- `docs/status/evidence/placement_prior/g1/depth_bootstrap06/depth_coverage.json`
