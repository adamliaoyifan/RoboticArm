# 2026-11-14 -- Selected G/O production wiring

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-PRODUCTION-WIRING
- base_revision: b6be17ab83221c26e7de812fb5cf5cbc974e82d0
- started_at: 2026-11-14T19:07:57+08:00
- completed_at: 2026-11-14T19:28:38.670450+08:00

## Summary

Selected production composition/session and G initialization ordering implemented;
component qualified, whole-model G remains pending.

## Requirement

Generation1 plan: one owner throughout launch/driver/prepare/runtime/placement,
cheap native pinned references and deterministic declaration-before-observation.

## Changed

Shared OperationMapSession and MapReference; native O/G pin_reference APIs;
focused selected map launch module; driver/pickup consumption; owned runner
backend CLI and G receipt capture; immutable startup ordering parameter and
Store write gate. Documentation and behavioral tests updated.

## Verification

Source04 and installed01 each476tests+22subtests, zero failures/errors/skips.
Build78 stable2153inputs; installed package paths and exact runtime bytes recorded.
Actual isolated G node early-cloud/init/measurement/reset path passes, resources
closed. No Gazebo/controller run. Source01 collection failure preserved; unused
ROS launch test discovery hooks disabled for component tests.

## Result

PASS at bb3dc441c207985bcb711d27c0b8a9d8829cef7c for component matrix. Parent remains active. Paired declaration-age
probe separately establishes G/O mismatch at1.001/5s with zero observations;
follow-up must align declaration-only lifecycle admission before G rehearsal.
No sensor-age increase or artificial stamp refresh is authorized by this pass.

## Pointers

- docs/plans/LOADING_G_PRODUCTION_WIRING_20261114.md
- docs/agents/discuss/2026-11-14_1907_loading-g-production-wiring.md
- docs/status/evidence/loading_tolerance_go/20261114/g_production_wiring/REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/g_production_wiring/declaration_age_comparison.json
