# 2026-11-13 -- S2 pickup-view O owner implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-OWNER
- base_revision: de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f
- started_at: 2026-11-13T17:51:42+08:00
- completed_at: 2026-11-13T18:34:11+08:00

## Summary

O/source-owned read-only pickup-view prepare service committed.189 scoped tests
and209 installed checks pass; executed recovery and the parent remain open.

## Requirement

Consume only actual owner-retained unresolved probes, exact raw acquisition,
latest O/original placement/full static scene; no motion or perception tuning.

## Changed

- joint_operation/view_context.py, view_owner.py and exact scene retention in view_motion.py.
- prepare_node.py minimal owner wiring; PickupViewPlanV2/PreparePickupViewV2 and installation checks.
- Focused source/native tests; repair old O regression workload to actually change classifications.
- src/luggage_planning/README.md and docs/architecture/production_orchestration.md.

## Verification

- `python3 docs/status/evidence/loading_tolerance_go/20261113/s2_view_owner_gate.py s2_view_owner_09`:134PASS.
- Same runner, `s2_view_owner_native_04 --native`:4PASS.
- Same runner, `s2_view_owner_motion_01 --native --suite motion`:7PASS.
- Same runner, `s2_view_owner_preparation_01 --native --suite preparation`:26PASS.
- Same runner, `s2_view_owner_endpoints_01 --native --suite endpoints`:7PASS.
- Same runner, `s2_view_owner_observer_02 --native --suite observer`:11PASS.
- `scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261113/build_17_view_owner_final`:PASS,unchanged inputs.
- `scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/loading_tolerance_go/20261113/install_check_17_view_owner.json`:209PASS.
- Native/raw/stored inventory audit: exact, all workers terminal. No Gazebo/controller.

## Result

- pass at `8060eabe7dffa8f00a618d67bbb88c78b9f64989` for this subtask only.
- Conditional unique same-box association remains required, not implemented by this preparation service.

## Pointers

- docs/plans/LOADING_TOLERANCE_S2_VIEW_OWNER_20261113.md
- docs/agents/discuss/2026-11-13_1751_loading-s2-view-owner.md
- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_OWNER_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_OWNER_CAPTURE_AUDIT.json
