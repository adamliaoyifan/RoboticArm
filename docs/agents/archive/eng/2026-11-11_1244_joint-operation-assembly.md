# 2026-11-11 -- Complete-operation assembly and native certification prerequisite

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- base_revision: e1d5b45b
- started_at: 2026-11-11T12:13:18+08:00

## Summary

Implemented a bounded operation assembler and real private MoveIt certification
port. ST-3-ASSEMBLY remains open until endpoint/provider/service integration and
its production adoption evidence are complete; this is a prerequisite checkpoint.

## Requirement

Preserve paired pick/place branches, full q winding, actual-start alignment,
carrying connection, frozen envelope and phase scenes. Only return a complete
plan after timed controller samples, endpoint FK and native collision checks.

## Changed

- Added private world-pick, attached-carry and settled-world retreat composition.
  Replaces only the explicitly associated pickup object; retains other cargo.
  Resets payload allowances to the suction interface, preserving structure ACM.
- Added bounded branch assembly with shared deadline and certification reserve.
  Failed carrying connection can select another pick branch. Failed alignment
  skips that pick branch's place alternatives, retaining the branch budget.
- Added native certification through ValidateRouteV2 with original knots and
  controller quintic samples. Independently verifies captured-model world FK,
  explicit release-gap policy, actual phase payload geometry and receipt binding.
- Added independently bound settled-box pose to the still-unadopted V2 plan
  schema/contract/adapters; release poses retain the existing place field names.
- Hardened atlas carrying-check port: requires literal bool so a truthy verdict
  object cannot admit a rejected payload. No qualification or runtime atlas change.

## Verification

- 170 passed, zero skipped: focused contract/binding/barrier/scene/planner/native
  certification/connection-port/atlas suites. Isolated generated messages built.
- Real MoveIt whole-chain fixture certifies six legs; original state and middle
  connectors use real private MoveIt/OMPL services in the combined assembly case.
  Local endpoint branches in that combined case are explicit precomputed FK
  fixtures, not native IK or measured production perception.
- Real retreat-only obstacle rejects specifically at place_retreat COLLISION.
  Unknown-world default ACM cannot mask payload collision. Missing/undersized
  attachment, broad payload allowance, wrong FK and wrong release/settled offset
  reject before submission. Stale receipts, deadlines and alternatives exercised.
- Failed attempts retained: ROS PYTHONPATH overwritten at collection; strict
  float equality missed geometry epsilon; generated array/list assertion failed
  after a valid native receipt. No product threshold changed to obtain a pass.

## Result

Prerequisite committed at `e5d44afc`; gate passes; native endpoint adapter, admitted measured candidate
provider, preparation callback, execution effects and deploy_update qualification
remain. No deployment performance, continuous collision proof or hardware claim.

## Pointers

- `docs/agents/discuss/2026-11-11_1212_joint-operation-assembly.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/run_07/`
- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
