# 2026-11-11 -- Prepared-plan ownership of frozen observation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-PREP-OBS
- base_revision: 5c0fdd9da1dacf297a35baaff0d599a513529d45
- started_at: 2026-11-11T18:19:13+08:00
- completed_at: 2026-11-11T18:46:51+08:00

## Summary

Production preparation now retains its exact observed acquisition before native work, queries that retained sampling context through an independent typed service, and stores the immutable observation binding with the issued plan. Existing current-frame quality wire API is unchanged. Current-box ID/generation changes revoke evidence and block old in-flight contexts.

## Requirement

ST-4-PREP-OBS generation1, plan489aedfc. New camera frames cannot substitute frozen samples; a revoked/expired/model-changed token cannot create or renew retention during verification, produce PLAN_READY or silently rebind issuance. Final live q/OCC/world checks remain mandatory. This closes preparation ownership only; full production execution/attachment/vacuum/observed-OCC integration is still required by the full goal.

## Changed

- New `EvaluateFrozenSuctionV2` service delegates to the same existing directed quality kernel over the retained owner context; no current-frame fallback.
- Retention check-only expected binding, identity epoch barrier across copying, detector source-epoch revocation/current provider guard.
- Actual `JointOperationPrepareNode` and preparation/quality ports: retain first, query exact policy/samples, final owner token verification and live local q/OCC checks, mandatory issued metadata.
- Issuance registry stores immutable provenance within its byte limit; duplicate publication cannot replace/drop it. CheckPreparedOperationV2 returns independently retained provenance.
- Closest sensor/orchestration docs and F25/F26 inventory adoption status updated; both remain pending whole execution adoption. Other shared formatting/edits were not committed.

## Verification

- Exact environment/commands: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-PREP-OBS/native_03/commands.sh`; old-source counterexample bootstrap `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-PREP-OBS/native_03/counterexample.py`.
- `python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_prepared_observation_native.py`: final 7 pass in 2.97s. Real root + three native backends; frame replacement preserves original sampling hash; revocation/expiry/model/forged binding/missing frozen quality refuse; local OCC changing during owner RPC refuses.
- `python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_preparation_native.py`: 15 pass in 3.94s under prepare_regression_01, before the final one-line local OCC read-order correction. New final-source gate directly covers that correction. The old domain-change test is superseded by explicit frozen revocation: new frames alone do not invalidate a pinned acquisition, proven by the independent new native positive.
- `python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_issuance_native.py`: 11 pass in 8.21s; all actual prepare/check RPC. Source-generation fixture explicitly revokes at the upstream epoch as production does.
- `python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_issuance.py src/luggage_perception/test/test_frozen_suction_service.py src/luggage_perception/test/test_frozen_suction_observation.py src/luggage_planning/test/test_joint_operation_contacts.py`: 162 pass / 17 opt-in ROS tests skipped, 1.14s. New root/native gate executes the relevant actual frozen-service interfaces separately.
- Counterexample `occ_race_before_01`: one expected failing case on archived pre-correction source, actual old response PLAN_READY despite delivered pending OCC. Full input/topic/native/response/model/compiled-source evidence preserved. Final native_03 same case returns PREPARATION_SNAPSHOT_CHANGED and no plan. This demonstrates sensitivity to the broken implementation, not only a green spelling check.
- Isolated messages build24.2s, perception build0.61s, planning install pass; 8 installed modules/scripts equal source and three generated service fields verified.
- Frame baseline 50/50 pass, migration_ready=false with24 obligations pending. Capture hash/size checks pass; all three native backends exit0 and both workers stop per run. Domain175 native test windows verified not overlapping. Total evidence 45847464 bytes (<256MiB). No Gazebo/controller/hardware launched, no reliability/latency gain claim.

## Result

Pass at `6db6dbab2e041038f053e8b2046b43857122ebe9` for production preparation's frozen-observation ownership. Full ST-4 and the goal remain active: actual execution still must consume the issued binding with confirmed attachment/seal, native current-source checks, exclusive unchanged trajectory submission, release/retreat and observed OCC commit.

## Pointers

- `docs/agents/discuss/2026-11-11_1818_joint-operation-prepared-observation.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-PREP-OBS/native_03/summary_overall.json`
