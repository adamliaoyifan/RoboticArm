# 2026-11-11 -- Original operation suffix native revalidation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-REVALIDATE
- base_revision: 4694b20671c67b5585a8413ed27ad6a93975f6ff
- started_at: 2026-11-11T16:30:20+08:00
- completed_at: 2026-11-11T16:56:06+08:00

## Summary

Implemented the read-only MoveIt revalidation port for original complete-operation timed suffixes under the current full scene and actual attachment. This is a bounded ST4 prerequisite; actual controller/vacuum/OCC owner integration remains open.

## Requirement

Original canonical six-leg/phased chain, identity and intended box target remain bound. Explicit authoritative certificate/source/contact/settled-slot admissions are mandatory, including literal boolean approvals. Actual joint winding and live payload phase must match. No IK, replanning, execution, J6 edits, scene write or OCC commit. All named deterministic cases must pass; this AND gate checks functional behavior, not per-robot statistical reliability.

## Changed

- `src/luggage_planning/luggage_planning/joint_operation_revalidation.py`: actual-geometry target FK, live phase consistency, current full-scene suffix certification, source recheck and bounded transport.
- `src/luggage_planning/luggage_planning/joint_operation_certification.py`: exact six-leg load phases, rejecting displaced attachment barriers.
- `src/luggage_planning/test/test_joint_operation_revalidation_native.py`: 42 native/consumer positive and refusal cases with full boundary capture.
- `src/luggage_planning/test/test_joint_operation_certification_native.py`: fixture context reuse and asserted teardown evidence.
- `docs/architecture/production_orchestration.md`: native port contract and remaining production adoption boundary.

## Verification

- Exact environment/command: `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-REVALIDATE/native_06/commands.txt`. Five-file pytest suite: 123 passed in 0.86s, comprising 42 new native cases and 81 supporting units, one execution per case. 21 native requests, 3160 requested sampled states; process exit 0 and executor joined. This is a synthetic full-model native fixture, not deploy execution or improved planning success-rate evidence.
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -x --tb=short src/luggage_planning/test/test_joint_operation_certification_native.py`: 10 passed in 0.91s with the explicit native certifier and connector executable/evidence environment, captured regression log and dedicated manifests.
- Actual prepare RPC regression `test_joint_operation_preparation_native.py`: 15 passed in 3.87s, captured regression log and dedicated manifests. It passed canonical-phase change; revalidation owner callbacks are not part of this preparation path.
- `cmake --build /tmp/joint_operation_native/build/luggage_planning --target install -j2`: passed; ordered local overlays installed import and exact final source/install byte equality passed. The only source change after final suite was module docstring formatting.
- First native released-scene failure preserved at `native_01`: equivalent FK quaternion differed by ~1e-16 and exact ROS payload comparison refused. Canonicalization now uses only existing operation numerical-pose equivalence; endpoint tolerances unchanged. Earlier ROS-only install probe omitted description dependency; correct local overlays fixed the probe, not product behavior.
- Boundary captures include original plan, current full scene, actual geometry, native request/response and structured result. Recorder/service/source/contact failures refuse. Fixture admissions do not establish real production observation or contact validity. No Gazebo, controller or hardware action.

## Result

- pass at `9c93c8ffbe3cd4241d7d55b47d24164e75d95fed` for ST-4-REVALIDATE only. Whole ST4 and ST0–4 remain incomplete until actual owner callbacks and production execution adoption pass.

## Pointers

- `docs/agents/discuss/2026-11-11_1630_joint-operation-native-revalidation.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-REVALIDATE/native_06/summary.json`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-REVALIDATE/native_01/failure.json`
