# 2026-10-17 -- Separate physical attachment from measured body axes

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn was progress: exact geometry and source audit established the simulation body-axis mismatch. Implemented repair at clean product commit 15772cde. Production sim controller installs a physical relation provider on SimVacuumBackend. After measured admission, backend uses the admitted live tool pose and a fresh bounded named Gazebo model-pose query to freeze a separate tool-to-model relation. Current model/generation is checked before and after observation; missing/malformed/nonfinite/incorrect-model observations or epoch changes refuse attachment before scene effects. Physics-only data is never used to construct measured scene geometry or the returned grasp. Hardware does not install this provider. Rehearsal records physical_attachment.jsonl separately for the upcoming native audit. Legacy backend construction without a provider remains supported for existing isolated fixtures; production sim wiring is covered by the node test.

Actual ROS node construction, v2 callback, adapter, backend and follow path are tested with a non-square measured box and 90-degree physical axis difference. Tests verify original physical pose is preserved, measured scene/response is unchanged, a moved TCP transports the frozen physical relation without re-reading GT, and unavailable physics causes zero scene/follow effects. Probe/parser and epoch-change tests cover failure paths. Two initial test-fixture defects (runtime identity shape and default quaternion w) were corrected before the diagnostic red/green check. Removing only the production provider binding makes both key callback tests fail; source restored before final checks. Final 72 relevant attachment/release/vacuum tests pass, luggage_planning build passes, diff check passes. Domains 7/8 empty. No Gazebo or motion this turn.

Native acceptance remains pending: rerun original two-box rotated sparse-observation fixture at this clean revision, retaining physical attachment relation, exact route, release contacts and final verification. Physical model orientation will now differ from measured body orientation by the preserved registration; do not score raw model yaw against measured body yaw without accounting for that relationship. Do not assume the previous 47 mm failure disappears or change its positional/safety acceptance. All original F1/F2/F3 and paired performance gates remain incomplete.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/sim_physical_attachment.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/test/test_sim_physical_attachment.py`
- `docs/status/evidence/placement_prior/g1/physical_attachment_fix01/tests.log`
- `docs/status/evidence/placement_prior/g1/physical_attachment_fix01/missing_wiring_red.log`
- `docs/status/evidence/placement_prior/g1/physical_attachment_fix01/red_procedure.json`
- `docs/status/evidence/placement_prior/g1/physical_attachment_fix01/build.log`
