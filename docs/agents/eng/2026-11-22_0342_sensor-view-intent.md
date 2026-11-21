# 2026-11-22 -- Portal-qualified bounded sensor-aware startup intent

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: 3ec2fd7a86759abf137c7138cb5c5b976c8ea3d3
- started_at: 2026-11-22T03:20:08+08:00
- completed_at: 2026-11-22T03:51:11+08:00

## Summary

Generation8 (PACKING-SEARCH-20261119 / ADMISSION-ROOT-REPAIR, claimed03:20:08 at base3ec2fd7a) qualifies the calibrated portal on the fixed generation7 poses and implements a bounded, explicit-input startup intent selector. Actual sensor/map and native motion authority remain separate from predictions. The source/installed behavior, build/install and installed fixture gates pass; no live product success is claimed.

## Requirement

Follow plan f4cdb013d4bba0dbac43afd92f6c3a9f1740163d within the original eight-hour deadline. No simulator truth, physical action, score, safety relaxation, extra native IK or map RPC. Only adopt an intent after paired floor/volume prediction controls and preserve the full-arm unknown-interior guard.

## Changed

- ROS-free portal/box/mesh visibility math, identity-bound measured-map and own/public geometry inputs, and a separate bounded intent policy.
- Immutable initialization context retains the already captured pre-view snapshot. The driver moves its existing scene read before intent selection; caller explicitly passes that evidence.
- Fixed four-intent pool, at most1200 sparse unknown targets, per-intent measured-state refinement, and a single shared10s allowance before the existing native IK and guarded action.
- Baseline retention for unsupported optional models/no paired gain; malformed identities and exhausted allowance refuse. Record exact gained/lost masks and native/hint branch differences.
- Focused controls, adjacent documentation, install inventory, height-consumer registration and demonstrated regression-closure guidance.

## Verification

- Portal-filtered fixed comparison: baseline119/3227 predicted unknown floor/volume; guarded half-plus178/3704 and centred158/3497. Counts remain finite-model predictions, not observed free space.
- Archived production-selector invocation selected half-plus in0.566s with823 unknown targets (stride9), leaving9.434s for the existing native IK. Its hint equals the already guarded generation7 endpoint. One source invocation, no new native call or motion.
- Source and installed behavior suites:165 passed each, zero failures/errors/skips across nine affected files. Fifteen-package production build passed with no drift;291/291 install checks passed. Final installed fixture selected the same target/hint/keys/masks/scores in0.5523s, leaving9.4477s for native IK. Exact model/start/scene/guard/constraints/stable-native and mesh identities support reuse of the prior199-state guarded endpoint; no new native call. Early collection, transformed-tangent and fixture-assertion failures are retained in commands/.

## Result

Implementation commit4c09adb5 passes these scoped offline gates; the129-file evidence seal and all seven ancestor seals verify. Evidence commit9d384425 and lifecycle completion03:51:11 preserve the exact scoped result. Physical floor-source metrology, actual information gain, prepare/connection, full cycle, original3 and capacity remain open. Historical verdicts/resource deviations remain unchanged.

## Pointers

- `docs/plans/PACKING_VIEW_INTENT_IMPLEMENTATION_20261122.md`
- `docs/agents/discuss/2026-11-22_0320_view-intent-g8.md`
- `docs/status/evidence/packing_admission_repair/20261122/view_intent_implementation/portal_qualification.json`
- `docs/status/evidence/packing_admission_repair/20261122/view_intent_implementation/source_fixture.json`
- `docs/status/evidence/packing_admission_repair/20261122/view_intent_implementation/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/ENGINEERING_STATUS.md`
