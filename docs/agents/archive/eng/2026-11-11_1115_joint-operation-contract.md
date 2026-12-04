# 2026-11-11 -- Complete operation plan contract

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-CONTRACT
- base_revision: d79bd046
- started_at: 2026-11-11T11:03:56+08:00
- completed_at: 2026-11-11T11:13:45+08:00

## Summary

Added the approved independent plan-only service schema and immutable complete
operation plan contract. It binds directed pick/place geometry, predicted
attachment, identity, timed joint trajectories and event barriers. This is
substrate; it does not implement the service callback, certify collision freedom
or adopt a new production execution path. Full ST-0..4 remain incomplete.

## Requirement

Reject incomplete phases, absent/reordered barriers, discontinuous joint winding,
identity mismatch, untimed motion and post-plan J6 edits; accept a complete
chain, build generated messages and verify real CDR round trips.

## Changed

- `joint_operation_contracts.py`: immutable plan/leg/knot records, strict binding,
  stationary attachment/release barriers and complete-plan SHA256.
- `joint_operation_adapters.py`: generated ROS bindings with independently
  retained expected identity/digest and existing attachment/joint adapters.
- Four generated interfaces and CMake registration; normative frame contract.

## Verification

- Pure suite: 32 passed. ROS Humble/generated-message suite: 40 passed,
  zero skipped. Real CDR plan and service-response round trips included.
- Isolated `/tmp/joint_operation_msgs` colcon build: one package passed.
- Initial collection failure exposed an unnecessary ROS/model-loader dependency;
  removed it. CDR test exposed fixed-array numpy scalar decoding; corrected
  adapter conversion. Logs/JUnit preserved, no simulation was started.

## Result

- pass for ST-3-CONTRACT at `6c0cd41d` only. Planner, native whole-chain
  certification, service handling and execution adoption remain required.

## Pointers

- `docs/agents/discuss/2026-11-11_1103_joint-operation-contract.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-CONTRACT/`
- `docs/architecture/frame_contracts.md`
