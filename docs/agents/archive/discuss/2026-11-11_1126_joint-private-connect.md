# 2026-11-11 -- joint-private-connect

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-NATIVE-CONNECT
- depends_on: ST-3-CONTRACT
- revision: 70f8b561
- generation: 1
- plan_revision: d79bd046
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 11:26 -- codex/gpt-6

Add native MoveIt/OMPL joint connector operating exclusively on a supplied private full PlanningScene. Preserve exact six-joint start/goal and winding; validate model/request/snapshot identity, bounds and densely interpolated states with the existing 0.01 rad checking step. Bounded deadline, empty output on incomplete/refused checks; geometric output never executable. Add ROS transport for whole-chain consumer. Native behavioural tests must accept a real planner free-scene path, reject collision/start/model mismatch, preserve private scene and reject stale wire responses; source-first tests and isolated builds with logs/JUnit. This is native connector prerequisite, not full ST-3 completion.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `src/luggage_planning/src/grasp_local_check_node.cpp`
- `docs/architecture/placement_prior.md`

## Open

- Add native MoveIt/OMPL joint connector operating exclusively on a supplied private full PlanningScene. Preserve exact six-joint start/goal and winding; validate model/request/snapshot identity, bounds and densely interpolated states with the existing 0.01 rad checking step. Bounded deadline, empty output on incomplete/refused checks; geometric output never executable. Add ROS transport for whole-chain consumer. Native behavioural tests must accept a real planner free-scene path, reject collision/start/model mismatch, preserve private scene and reject stale wire responses; source-first tests and isolated builds with logs/JUnit. This is native connector prerequisite, not full ST-3 completion.

## Claim -- eng/codex -- 2026-11-11 11:26 -- codex/gpt-6

- started_at: 2026-11-11T11:26:51+08:00
- claimed_generation: 1
- claimed_plan_revision: d79bd046
- claimed_dependencies: ST-3-CONTRACT=1

## Result -- eng/codex -- 2026-11-11 11:49 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T11:49:55+08:00
- revision: 46a6d8d73d093981c4ea267ffd5b62057aeccf21
- tests: Isolated native build passes; 83 passed, zero skipped; launch compiles; no live or deployment qualification.
- summary: Private native MoveIt/OMPL connector and real ROS Python consumer; prerequisite only, full ST-3 remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-NATIVE-CONNECT/run_09

