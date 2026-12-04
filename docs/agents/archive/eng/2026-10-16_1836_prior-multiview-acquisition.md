# 2026-10-16 -- Certified multiview acquisition and live 3D snapshot

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit 4ea50d77 adds a bounded scene-bound camera intent file (1-3 additional
targets) to the non-scored bootstrap. Uses inherited certified observation
route planning/execution and owner depth integration, no new motion channel.
Five input contract tests and luggage_gazebo build pass. Additional targets
23 and 7 from observation_ik01 retain native checked camera poses; actual
complete routes are certified by the normal service during execution.

Exclusive non-scored depth_multiview01 ran from a clean dedicated domain.
Initial view and two additional views executed successfully; nine settled
frames integrated. Unknown voxel ratio ends 0.34716. The real owner volume
service succeeds with revision 10 and acquisition stamp 34585000000, exporting
22327 free / 11873 unknown active voxels. Prior consumes that snapshot but
returns NO_VALID_GRASP after 16 COLLISION verdicts, 5.8624s, zero choices.
No pickup occurred (acquisition-only stop). This demonstrates complete new
volume service wiring, not successful placement or efficiency gain.

Exact request/response CDR, depth/TF bag, certification/driver boundaries and
diagnosis preserved. Own sim stopped, dedicated-domain scan empty. Next use
actual volume to localize remaining blocked required space and evaluate lower
viewpoints; two added high/medium views are insufficient, and repeat counts
alone are not supported as a fix. Keep margins and unknown policy unchanged.
CORE/F1-F3 and performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_multiview01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/depth_multiview01/cycle/depth_bootstrap.json`
- `docs/status/evidence/placement_prior/g1/observation_ik01/additional_targets.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/luggage_gazebo/depth_observation_targets.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
