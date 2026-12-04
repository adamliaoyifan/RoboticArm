# 2026-11-11 -- Preparation-owned complete-plan issuance

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-ISSUANCE
- base_revision: 9c93c8ffbe3cd4241d7d55b47d24164e75d95fed
- started_at: 2026-11-11T16:59:11+08:00
- completed_at: 2026-11-11T17:16:56+08:00

## Summary

Preparation now retains only its own completed certified plans after final response capture. A generated read-only RPC checks a complete client plan against the independently retained owner identity/digest; a client-supplied nonempty certificate is insufficient. This closes provenance for a future execution adapter, not actual production execution.

## Requirement

Owner-only issuance, full original binding, bounded count/bytes/monotonic lifetime, checks cannot renew retention; restart/expiry/eviction/replacement invalidate. Failed preparation/capture/issuance returns inactive. Actual prepare/check RPCs must discriminate positive and forged/resealed/stale cases. Deterministic AND over all cases, one execution each; no robot reliability or performance claim. Frozen source/CDR/model/binaries/logs and teardown evidence are required. Capture budget 256MiB, missing capture gives not_evaluated.

## Changed

- `joint_operation_issuance.py`: process-local thread-safe immutable plan registry; 16 plans / 16MiB canonical bytes / 300s defaults, configurable storage policy. Full recheck after potentially lengthy digest validation prevents an expired positive.
- `joint_operation_prepare_node.py`: owner-only issuance after successful response capture; read-only `/joint_operation/check_prepared`; exceptions refuse with observable reasons and release busy lock.
- `CheckPreparedOperationV2.srv` and message CMake registration; normative frame/orchestration docs; new F25 inventory row remains pending for whole integration. Only F25 was staged; unrelated pre-existing inventory reformat/edits remain in working tree.
- Focused pure/native tests plus native fixture binary snapshots/hashes and asserted clean teardown. Existing 15-case prepare and 8-case binding regression retained.

## Verification

- Exact environment and command in `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-ISSUANCE/native_04/commands.txt`.
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_issuance_native.py src/luggage_planning/test/test_joint_operation_issuance.py`: 28 passed in 8.19s (11 native + 17 pure), final native binaries frozen and hashed before launch. Actual newer observation generation is published and recertified through prepare; prior owner-issued plan then fails actual check RPC.
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_preparation_native.py src/luggage_planning/test/test_joint_operation_bindings.py`: 23 passed in 3.91s.
- 20 actual check RPCs captured. Full root native boundary CDR SHA/lengths verified, native backend exits [0,0,0], both executors stopped. Final capture ~13.8MB within 256MiB. Synthetic measured/native model only; no deployment movement, controller or source-validity qualification.
- Isolated `colcon --log-base /tmp/joint_operation_msgs/log_issuance build --packages-select luggage_msgs --build-base /tmp/joint_operation_msgs/build --install-base /tmp/joint_operation_msgs/install`: passed. Ordered ROS/workspace/msgs/native/description local overlays then `cmake --build /tmp/joint_operation_native/build/luggage_planning --target install -j2`: passed.
- Fresh perception install `colcon --log-base /tmp/joint_operation_perception/log_02 build --packages-select luggage_perception --build-base /tmp/joint_operation_perception/build --install-base /tmp/joint_operation_perception/install --cmake-args -DBUILD_TESTING=OFF`: passed. Added its local overlay; generated check service, final installed preparation/registry imports and byte equality passed. Existing workspace install omitted the new perception module; no workspace install was overwritten.
- Preserved first native_01 failure (1 failed,9 passed): fixture attempted dataclasses.replace on a custom-init DirectedSuctionContext. Fixed fixture construction; no production relaxation. Pre-run CLI argument placement, missing ROS build environment and incomplete dependency overlay attempts are preserved separately, not product failures. Final native/regression rerun justified by rebuilt native binaries and stronger binary/teardown capture.

## Result

- pass at `52a6b6d55db5507df94048e9e7bfea7765f25485` for ST-4-ISSUANCE only. Whole ST4 remains open: actual current-source/contact/slot owners, controller timed-path submission, vacuum/attachment/release barriers and observed OCC commit need production adoption and integration evidence.

## Pointers

- `docs/agents/discuss/2026-11-11_1702_joint-operation-issued-plans.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-ISSUANCE/native_04/summary.json`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-ISSUANCE/native_01/failure.json`
