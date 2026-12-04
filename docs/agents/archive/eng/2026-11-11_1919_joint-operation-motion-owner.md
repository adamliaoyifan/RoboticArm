# 2026-11-11 -- Production shared motion ownership

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-OWNER
- base_revision: 6db6dbab2e041038f053e8b2046b43857122ebe9
- started_at: 2026-11-11T18:51:55+08:00
- completed_at: 2026-11-11T19:19:39.324815+08:00

## Summary

The actual MotionPlannerNode now owns one explicit session across each legacy action and all its MoveGroup/ExecuteTrajectory/FJT transports. It refuses concurrent actions, preserves ownership across unknown/late acceptance and cancellation, and supports a separate complete-operation session spanning per-leg strict motion and event barriers. Correlated outer cancellation now reaches the actual inner controller; an acknowledged cancel is not terminal discharge.

## Requirement

ST-4-OWNER generation1 / plan489aedfc, dependent ST-4-MOTION. Every real legacy motion entry uses the same owner; only rejection/terminal action status plus handler completion releases ownership. Unknown acceptance/result/send/cancel cannot authorize fallback or another action. Complete-operation session ownership and strict per-leg submission use separate locks to prevent recursive deadlock. A stopped old callback cannot cancel/discharge a newer action. This closes motion-node ownership wiring only; full execution/vacuum/frozen-contact/observed-OCC production adoption remains active in the parent.

## Changed

- New focused ROS-free motion_ownership.py: explicit two-level owner, narrow action-client wrapper, one public result future after owner consumption, correlated stop and bounded diagnostic snapshot. No force-clear API.
- Real MotionPlannerNode's three execute callbacks and cancel callback share one owner. Its MotionExecutor's two action clients and direct named-pose FJT client track before dispatch. Existing successful payloads remain unchanged.
- Closest production orchestration contract updated.
- Behavioral native/offline tests. Two existing stale fixtures updated: named poses read current explicit sim-deploy-update asset rather than deleted example; GT-provenance fixture supplies the already mandatory frozen geometry. Only that fixture assertion uses existing 1e-9 coordinate precision; production geometry/policy unchanged. Shared unrelated dirty files preserved.

## Verification

- Baseline source callback counterexample: archived baseline_01/reproduce.py demonstrates two existing callbacks concurrently enter the synthetic backend and both succeed. This is source behavior with a synthetic backend, not a controller reliability test.
- Actual ROS counterexample cancel_before_01: outer cancel acknowledged, inner cancel count0; exact pre-stop owner/node, full test inputs/CDR/results/source, joined workers/native exit0 retained.
- Final native_04: `python3 -m pytest -q src/luggage_planning/test/test_motion_ownership_native.py` = 8 pass /0 skip, 0.91s, real registered MotionPlannerNode callbacks, all three wrapped clients and native bound-leg validation. The legacy planning body and controllers are synthetic. Includes normal transport, both timeout boundaries, actual outer-to-inner cancellation, session exclusion between legs and nonterminal strict cancellation. Seven ExecuteTrajectory goals, four controller cancels, eight explicit legacy UUID bindings, every cancelled UUID joined. Native backend exit0 and all case/controller/native workers joined.
- strict_regression_01: `python3 -m pytest -q src/luggage_planning/test/test_joint_operation_motion_native.py` =46 pass/0 skip,1.44s; actual native validation and synthetic controller,15 goals2 cancels38 native responses. Preserves raw winding, original knots, endpoint/source/receipt gates and uncertain transport ownership.
- unit_04: `python3 -m pytest -q src/luggage_planning/test/test_motion_ownership.py src/luggage_planning/test/test_timed_execution_budget.py src/luggage_planning/test/test_frame_migration_execution.py src/luggage_planning/test/test_joint_operation_execution.py src/luggage_planning/test/test_motion_planner_occupancy_scope.py src/luggage_planning/test/test_motion_boundary.py src/luggage_planning/test/test_named_robot_poses.py` =71 pass/0 skip,0.48s; includes23 ownership behaviors.
- Isolated `cmake --install /tmp/joint_operation_native/build/luggage_planning` pass; three installed core files byte-identical to final source and runtime imports/lifecycle probe use isolated installed modules. No global workspace install mutation.
- Retained failed native_01 fixture assumption/polling error (per-case join missing, explicitly not clean success), unit_02 two stale fixtures and unit_03 exact-float assertion failure before repairs. Native_02/03 intermediate passes retained; final native_04 adds complete action-ID joins with unchanged production source. Repetition served an unresolved capture-health obligation, not a speed campaign.
- Final profile commands, source/binary hashes, original plan/current scene/geometry/native/controller CDR and ownership snapshots retained. Capture checksums and cancellation joins verified. About4MiB (<128MiB budget). AND over named functional behaviors with one deterministic execution each; no robot success-rate/latency claim. No Gazebo/hardware/vacuum/map writes.
- Owned staged diff check clean. Global diff check reports only unrelated existing role-thread EOF whitespace; those files left untouched.

## Result

Pass at `a9a334189ff9c3ddcab71d669843f454457885f7` for the claimed ownership component. Full0–4 goal remains active: production complete-operation execution must consume preparation-owned frozen provenance with real source/seal/attachment gates, exact timed legs, release-world retreat, observed occupancy commit and launch/regression.

## Pointers

- `docs/agents/discuss/2026-11-11_1851_joint-operation-motion-owner.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-OWNER/summary.json`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-OWNER/capture_readme.md`
