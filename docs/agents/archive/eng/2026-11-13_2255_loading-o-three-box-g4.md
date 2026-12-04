# 2026-11-13 -- Full-model O floor/floor/stack witness

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-O-PROFILE-REGRESSION
- base_revision: 660220879c90689f46ceab80729799a1ef14c034
- started_at: 2026-11-13T22:32:42+08:00
- completed_at: 2026-11-13T22:56:06+08:00

## Summary

Frozen full-model O run11 completes3actual boxes floor/floor/stack. Functional Action contract passes; first-box physical enclosure+5.322mm remains a separate failure. No perception tuning or hardware inference.

## Requirement

Generation4 complete installed witness, raw boundaries/source/physical audit, no scored retry or behavior edit.

## Changed

Read-only evidence/report/plan checkpoint, no product behavior change. Offline emitted-trajectory cost reviewer added under evidence.

## Verification

- Exact simulation.py command in frozen G4 plan:THREE_BOX_PASS,root/driver capture true,teardown0/residuals[].
- audit_run.py:three actual successful status4 complete/empty terminal actions; every message hash passes.
- review_sampled_containment.py:box1 FAIL+5.322mm,box2/3 PASS_SAMPLED.
- review_recorded_contacts.py:zero recorded robot or loaded-box pairs; scoped evidence only.
- review_operation_costs.py:complete timing/trajectory-knot cost export, no speedup claim.
- scored build2064source hashes unchanged.

## Result

Functional pass at660220879c90689f46ceab80729799a1ef14c034; parent/S2 remain incomplete. Physical coverage retained open; active-view trigger,G,LiDAR and real qualification not_evaluated.

## Pointers

- docs/plans/LOADING_S2_O_PROFILE_REGRESSION_G4_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/O_PROFILE_REGRESSION_11_REPORT.md
- docs/agents/discuss/2026-11-13_2232_loading-s2-o-profile-regression-g4.md
