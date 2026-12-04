# 2026-11-11 -- Private native MoveIt connection prerequisite

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-NATIVE-CONNECT
- base_revision: 70f8b561
- started_at: 2026-11-11T11:26:51+08:00
- completed_at: 2026-11-11T11:49:55+08:00

## Summary

Native private-scene MoveIt/OMPL connector and real ROS Python consumer committed
at `46a6d8d7`. This closes only the connection primitive, not ST-3 or the goal.

## Requirement

Preserve exact six-joint endpoints/winding and independently checked scene/model
identity; use private full scenes including attachments; bounded search and
interpolation checks; no executable output or live scene mutation.

## Changed

- Internal `PlanSnapshotJointPathV2` carries original scene CDR bytes and hashes.
- Native planner has no start repair adapters, checks bounds/collision at <=0.01
  rad, and caps checked states at 50000. Failure returns an empty path.
- Consumer rejects mismatched, timed, incomplete, undersampled or shifted output.
- Explicit launch requires caller-supplied current model/configuration parameters.

## Verification

- Isolated messages and planning builds pass; launch compiles.
- Final source-first gate: 83 passed, zero skipped. Real native fixture exercises
  endpoint preservation, J6 winding, actual attachment collision, limits, model
  and scene identity, deadline, private scene isolation and production Python port.
- Earlier harness and CDR-identity failures retained. Reconstructed manifests
  explicitly mark missing historical metadata; they are incomplete evidence.
- No deployment model, Gazebo, controller or physical robot run. Native fixture
  teardown completed; no whole-chain or performance improvement claim.

## Result

- pass at `46a6d8d7` for this prerequisite only.

## Pointers

- `docs/agents/discuss/2026-11-11_1126_joint-private-connect.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-NATIVE-CONNECT/run_09/`
