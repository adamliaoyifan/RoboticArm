# 2026-11-11 -- joint-operation-contract

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-CONTRACT
- depends_on: none
- revision: d79bd046
- generation: 1
- plan_revision: d79bd046
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 11:03 -- codex/gpt-6

Implement approved independent full-chain plan contract and ROS service schema. Reuse typed timed-joint segments; bind pick/place, prediction, observation, snapshot, model, request and ordered attachment/release barriers. No incomplete chain may be admitted. Pure tests must reject identity drift, missing/out-of-order barriers, discontinuous joint paths, post-plan J6 changes and untimed motion; accept a complete chain. Build and serialize generated messages. Source-first tests and evidence under ST-3-CONTRACT; this unit alone does not close ST-3/4.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `docs/architecture/frame_contracts.md`

## Open

- Implement approved independent full-chain plan contract and ROS service schema. Reuse typed timed-joint segments; bind pick/place, prediction, observation, snapshot, model, request and ordered attachment/release barriers. No incomplete chain may be admitted. Pure tests must reject identity drift, missing/out-of-order barriers, discontinuous joint paths, post-plan J6 changes and untimed motion; accept a complete chain. Build and serialize generated messages. Source-first tests and evidence under ST-3-CONTRACT; this unit alone does not close ST-3/4.

## Claim -- eng/codex -- 2026-11-11 11:03 -- codex/gpt-6

- started_at: 2026-11-11T11:03:56+08:00
- claimed_generation: 1
- claimed_plan_revision: d79bd046
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-11 11:13 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T11:13:45+08:00
- revision: 6c0cd41d356cd80839cf133f044a95dca8da071a
- tests: 40 passed, zero skipped; isolated colcon luggage_msgs build passed
- summary: Independent plan schema and immutable full-chain binding implemented at 6c0cd41d. 40 tests pass including generated CDR plan/service roundtrip, malformed identity/barriers/joints rejection. Isolated luggage_msgs build passed. This closes contract substrate only, not full ST-3/4 or service/execution adoption.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-CONTRACT/

