# 2026-10-02 -- st09-q-qp-experiment

- status: open
- to_role: eng
- to_agent: claude-qp
- to_model: glm-5.3
- kind: subtask
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-Q
- depends_on: none
- revision: 555dbc5d3ad7966d348cdae6a0b4d1e5ec991e11
- generation: 1
- plan_revision: 7a31fc6
- dispatch_ready: no

## Post -- reviews/codex -- 2026-10-02 14:49 -- claude-code/gpt-5

Work only on experiment/st09-qp-preserved at 555dbc5d3ad7966d348cdae6a0b4d1e5ec991e11, using C0 contracts from ba0505d without injecting QP into production. Own only ST09-Q files from the frozen manifest. Reproduce box-0 with per-iteration blocked-knot diagnostics, reject the box-1 hull-invalid input before QP, and provide budgeted optimize_edge that cannot mutate controller, scene, vacuum or map. Q-core requires actual discovery and pass of all preserved QP tests, complete reasons for both historical failures, budget termination, zero controller effects and one synthetic positive certified by the shared contract. Q-benefit is optional and cannot block ST09-I or ST09-R. Deliver diagnostics, parameter hashes and a clean experiment commit; never edit production selector, executor, launch, messages or shared certifier.

## Pointers

- `docs/plans/frame_migration_st09_parallel_execution.md`
- `docs/plans/frame_migration_st09_planner_convergence.md`
- `st09_contracts/st09_acceptance_manifest.json`

## Open

- Preserve and complete the isolated QP diagnostic branch with blocked-knot evidence and an offline edge optimizer.

