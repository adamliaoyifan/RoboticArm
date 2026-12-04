# 2026-10-02 -- ST09-A placement Claude generation 2

- status: done
- to_role: eng
- to_agent: claude-map
- to_model: glm-5.3
- kind: subtask
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-A
- depends_on: none
- revision: ba0505dc0d5c180310ee778a5888771f5a8d9cde
- generation: 2
- plan_revision: 7a31fc6
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-02 15:16 -- codex/gpt-6

Base ba0505dc0d5c180310ee778a5888771f5a8d9cde. Execute ST09-A generation 2 using the frozen parallel and convergence plans and the prepared A+D execution note. Own only ST09-A files from st09_contracts/st09_acceptance_manifest.json. Reject all 24 saved slanted-wall candidates, run the 16-case matrix, compare centers and eight corners to independent expectations at 1e-9, preserve named unknown and observation-required outcomes, reject unsupported tilt, emit candidate_replay.json, exact node IDs, evidence, and a clean commit. Run A before separately claiming D; do not edit shared schemas, drivers, executor, mapper, or route modules.

## Pointers

- `docs/plans/frame_migration_st09_parallel_execution.md`
- `docs/plans/frame_migration_st09_planner_convergence.md`
- `docs/agents/eng/2026-10-02_1513_st09-ad-execution-plan-claude-map.md`
- `st09_contracts/st09_acceptance_manifest.json`

## Open

- Implement exact placement hull legality, observation requirements, and floor-first deep-first deterministic candidate ordering.

## Claim -- eng/claude-map -- 2026-10-02 15:18 -- claude-code/glm-5.3

- started_at: 2026-10-02T15:18:21+08:00
- claimed_generation: 2
- claimed_plan_revision: 7a31fc6
- claimed_dependencies: none

## Result -- eng/claude-map -- 2026-10-02 15:53 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-10-02T15:53:11+08:00
- revision: 2cb46f93b3d3269fe50203317667a3b1438b6c62
- tests: tests/st09_parallel/A 29 passed; luggage_packing 127+81 subtests (1 standing-exempt live node); luggage_description 197+59 (5 pre-existing); luggage_planning 791+171 (1 pre-existing); tests/st09_parallel 98 passed
- summary: ST09-A g2 done at 2cb46f9 on implementation/st09-converge-a: exact chamfered-hull legality pre-truncation (24/24 saved slanted-wall candidates rejected, 444.6-463.1mm chamfer binding reproduced within 0.02mm), frozen deep-first sorting_key selection, OBSERVATION_REQUIRED starvation outcome + ObservationRequirement, support-tilt gate, protocol adapter; 29 A-tests green, all suites at pinned baseline.
- evidence: docs/status/evidence/frame_migration/ST09-parallel-A-ba0505d/candidate_replay.json
- evidence: docs/status/evidence/frame_migration/ST09-parallel-A-ba0505d/SUMMARY.md

