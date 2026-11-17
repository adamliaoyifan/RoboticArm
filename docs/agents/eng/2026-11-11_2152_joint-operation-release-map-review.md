# 2026-11-11 -- Whole-operation release-map checkpoint

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-INTEGRATION
- base_revision: aca85896aa1c35bae230c4eb6666ccd71eb0943b
- started_at: 2026-11-11T20:57:54+08:00

## Summary

Pre-seal contact selection is confirmed; after seal G stays fixed. Actual whole-host native rehearsal reaches confirmed release, but current O occupancy refuses the original retreat. User static-ULD premise is pending; no map-freeze or released-box filtering authorized.

## Requirement

Generation2, plan95d7063c, full positive/negative functional AND matrix including currentdeploy qualified atlas. Component passes cannot close integration.

## Changed

Typed ExecuteJointOperationV2 action, actual MotionPlannerNode ownership adapter, journal, O refresh/native revalidation, original-trajectory consumer and actual seal/release/observed-adoption ports remain work in progress. Corrected post-seal TCP reread after blocking actuator and preserve physical seal when measurement fails. Serialized late terminal consumption and made finalization/storage failure release callback mutex while retaining unresolved ownership.

## Verification

- offline_02:115 passed, source-first Humble; no hardware/Gazebo.
- native_cycle_02:FAILED after five controller legs and confirmed release; no retreat submitted. Native retry rejects sample0 COLLISION after actual O receives released-box optical points; complete boundary evidence retained.
- Original first rehearsal and missing-handle-field unit fixture failure retained separately.

## Result

Open; no complete cycle, production readiness, latency, reliability or capacity claim. Pending physical condition affects active-map policy; driver/currentdeploy integration/remaining negatives/install verification unfinished.

## Pointers

- docs/agents/discuss/2026-11-11_2057_joint-operation-full-integration-g2.md
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-INTEGRATION/g2/native_cycle_02/native_refusal_summary.json
- docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-INTEGRATION/g2/offline_02/manifest.json
