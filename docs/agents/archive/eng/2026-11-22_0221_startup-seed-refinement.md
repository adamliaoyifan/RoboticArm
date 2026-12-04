# 2026-11-22 -- Measured foreground and startup seed continuity

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: d65d2e57385a6bc4a59f18f0d9c1dc143e2626b9
- started_at: 2026-11-22T02:03:37+08:00
- completed_at: 2026-11-22T02:23:59+08:00

## Summary

Measured-prefix analysis distinguishes actual foreground occlusion from a hypothetical filtering defect. A same-target alternative physical IK branch survives the full native guard scene. Commit `04155d5f41af49b57bb6605da42eab7153d85530` supplies a deterministic measured-state hint to the existing single native IK call, with unchanged action count and shared allowance. Environmental pedestal occlusion and physical floor-source classification remain unresolved product dependencies.

## Requirement

Generation2 follows `b602d4463c575f9cbf28040f47375ec831d13876` within the original eight-hour deadline. Use only measured data, calibrated scene and own-robot models. Preserve collision-aware native IK, whole-arm unknown guard, margins, support and map semantics. No live/scored run is authorized by this generation.

## Changed

- `startup_joint_target.py`: bounded named-state refinement, independent FK checks, shared limit validation and explicit nonconvergence.
- `startup_observation.py`: immutable measured seed, one native call with remaining allowance, original-state winding and boundary diagnostics.
- Focused driver/real-kinematics tests, adjacent simulation documentation and regression-closure skill.
- Static evidence separates 607 matched optical zero frames with no hull-crossing prefixes, 453 release unknown cells, model-compatible link2/pedestal foreground and eight strict pre-snapshot floor-cell witnesses.

## Verification

- Exact pytest argv in `commands/seed_installed_regression01/result.json`: four startup/driver files, 111 passed, zero fail/error/skip. Source-stage109 passed; deliberate installed-old driver control failed at unchanged hint, with the earlier collection failure retained separately.
- `scripts/production/build.sh --evidence docs/status/evidence/packing_admission_repair/20261122/observation_followup/production_build01`: 15 packages passed, concurrent_changes empty.
- `scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output docs/status/evidence/packing_admission_repair/20261122/observation_followup/install_check01.json`: 287/287 passed.
- `compare_guarded_routes.py --output native_guard_comparison02`: four exact native requests, healthy positive and explicit STATE_COLLISION negative qualified; both guarded route comparisons valid. No map acquisitions, simulator, controller/action or scored calls.
- `finalize_followup.py`: installed owned bytes match committed source; unchanged native executable/solver identity, implemented hint equals the already-guarded witness within1e-12 rad.

## Result

Scoped implementation/verification passed at `04155d5f41af49b57bb6605da42eab7153d85530`. The new209-file evidence seal and prior16883-file seal both verified; lifecycle completed at02:23:59. This is not full-goal completion, observed-map improvement, MoveGroup historical reproduction or a packing success claim. The bottom-layer physical source and camera viewpoint avoiding pedestal foreground still need work. Generation1 resource deviations and all historical acceptance verdicts are unchanged.

## Pointers

- `docs/plans/PACKING_VIEW_SEED_REPAIR_20261122.md`
- `docs/agents/discuss/2026-11-22_0203_admission-view-seed-g2.md`
- `docs/status/evidence/packing_admission_repair/20261122/observation_followup/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/observation_followup/summary.json`
- `docs/status/evidence/packing_admission_repair/20261122/observation_followup/implemented_seed_witness_equivalence.json`
