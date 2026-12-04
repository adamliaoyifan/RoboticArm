# 2026-11-13 -- scoped unavailable acquisitions

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-ACQUISITION-UNAVAILABILITY
- base_revision: 626d5c08faeefee25e8e5cb10e38c2538426d546
- started_at: 2026-11-13T21:01:01+08:00
- completed_at: 2026-11-13T21:11:15+08:00

## Summary

Separate completely identified per-acquisition unavailable frames from explicit revoke. Preserve original named evidence with all admission checks; capture exact rejected domain and transition.

## Requirement

Generation2 frozen plan and clarified legacy unscoped replay boundary.

## Changed

- `docs/architecture/production_orchestration.md`
- `scripts/production/check_install.py`
- `src/luggage_planning/README.md`
- `src/luggage_perception/luggage_perception/suction_acquisition_history.py`
- `src/luggage_perception/luggage_perception/directed_suction_service.py`
- `src/luggage_perception/luggage_perception/ros_suction_domain.py`
- `src/luggage_perception/scripts/luggage_detector_node.py`
- `src/luggage_planning/luggage_planning/joint_operation/prepare_node.py`
- `src/luggage_perception/test/test_acquisition_unavailability.py`
- `src/luggage_planning/test/test_joint_operation_preparation_native.py`

## Verification

66pure +27native prepare=93pass;14new unavailable cases;17opt-in transport skips disclosed.33raw rejection/transition pairs; zero source drift, complete hashes/teardown. Build12packages,218installed checks pass. Initial fixture error retained/fixed.

## Result

Scoped conformance passes, commit recorded in authoritative thread Result. Full-model三箱 and post-view matching/G remain open. No fitting/margin change.

## Pointers

- `docs/plans/LOADING_S2_ACQUISITION_UNAVAILABILITY_G2_20261113.md`
- `docs/status/evidence/loading_tolerance_go/20261113/ACQUISITION_UNAVAILABILITY_REPORT.md`
- `docs/status/evidence/loading_tolerance_go/20261113/ACQUISITION_UNAVAILABILITY_AUDIT.json`
