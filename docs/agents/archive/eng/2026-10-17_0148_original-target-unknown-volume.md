# 2026-10-17 -- Measured contacts checked at original placement target

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

63a2297c adds explicit PoseContractV2 requested-slot input to exact_prior_replay, preserving captured detection and snapshot and labeling the resulting request as a derived experiment. Syntax and diff checks pass; actual isolated native service run exercises the new option. Extracted exact revision21 surface publications from acquisition02 bag, joined against captured Prepare response and actual stats with existing typed/legacy checker. Original target position/quaternion from acquisition req-1a rows preserved in a hashed slot artifact.

Clean original_target_native01 checks four measured candidates at that original target. Cold call returns NO_VALID_GRASP in 1.655 s, zero choices. All four rigid-tool checks fail against private OCC voxel runs involving camera_link, eef_mount_adapter, and suction_panel. Reconstructed volume-run enumeration from the exact captured volume response: all 20 contacted runs contain only state0 (unknown), no observed occupied cells. This is insufficient observed clearance, not evidence of physical target infeasibility or offset failure. No full route attempted and no execution; F1/F2/F3/performance remain incomplete. Owned isolated services stopped, domain8 empty. Next identify observation poses covering these exact unknown cells, acquire measured data without changing OCC ownership/admission, then repeat same-target check.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_target_native01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/original_target_native01/result.json`
- `docs/status/evidence/placement_prior/g1/original_target_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/original_geometry_acquisition02/preprepare_surface_00/manifest.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
