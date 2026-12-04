# 2026-11-11 -- Original timed-operation controller transport

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-MOTION
- base_revision: 52a6b6d55db5507df94048e9e7bfea7765f25485
- started_at: 2026-11-11T17:31:49+08:00
- completed_at: 2026-11-11T17:42:57+08:00

## Summary

Added strict ExecuteTrajectory transport for one original complete-operation leg. No winding/time/derivative changes or global planning. Cancellation/timeout/uncertain transport retains the shared motion lock until a real terminal receipt is consumed.

## Requirement

ST-4-MOTION generation 1, plan 489aedfc. Native admission binds identity/digest/certificate/index/actual carry geometry/current scene; actual source and fresh raw joint start are rechecked before send. Success requires controller SUCCEEDED, MoveIt SUCCESS and fresh measured end q. This is a port acceptance, not completion of production owner adoption or ST-4.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation_motion.py`: owner-shared non-reentrant lock, native receipt binding, exact original goal, late-accept cancellation and terminal ownership.
- `src/luggage_planning/test/test_joint_operation_motion_native.py`: actual native/ROS action matrix and explicitly injected transport faults.
- `docs/architecture/production_orchestration.md`: motion and user-approved same-box frozen pre-grasp observation contracts.

## Verification

- Exact sourced environment and commands: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-MOTION/native_04/commands.sh`.
- `python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_motion_native.py`: 46 passed in 1.42s; six leg positives, refusal/freshness/winding/capture/late acceptance/cancellation and uncertainty gates. Functional AND over deterministic cases; not per-box reliability or latency evidence.
- `python3 -m pytest -q --tb=short src/luggage_planning/test/test_joint_operation_execution.py src/luggage_planning/test/test_joint_operation_contracts.py src/luggage_planning/test/test_joint_operation_certification.py src/luggage_planning/test/test_joint_operation_issuance.py`: 91 passed in 0.25s.
- `cmake --install /tmp/joint_operation_native/build/luggage_planning`: pass; installed module hash equals source (install_probe.json).
- Capture health pass: 38 real native RPC pairs, 15 real action goals, 2 actual cancellation requests, observed plan_kinematic_path calls 0, SHA256 verified, native exit 0, both executor workers joined, real action fixture motion lock released; approx 2.3 MB.
- `native_01` preserved first failure: numpy.uint8 UUID logging caused capture failure; actual native/goal/result retained. Converted evidence UUID to bytes/ordinary ints. `native_02` 27 passed, `native_03` 42 passed, final `native_04` 46 passed.
- Uncertainty cases inject non-transmitted futures and retain their isolated owner locks; they do not establish actual DDS fault behavior. No Gazebo, hardware or production actuator launched.

## Result

Pass at `760074591c71094208d8e589cee1987757548ee7` for ST-4-MOTION only. Production owner still must share this arbiter with legacy motions, implement actual current-source/contact/settled-slot owner callbacks and wire event/vacuum/observed-OCC barriers. ST-4 and the full goal remain active.

## Pointers

- `docs/agents/discuss/2026-11-11_1727_joint-operation-strict-controller.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-MOTION/native_04/summary.json`
