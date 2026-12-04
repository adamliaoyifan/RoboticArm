# 2026-09-14 -- SIM-R1-2 GLM-5.3 parallel dispatch

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Approved SIM-R1-2 for immediate parallel execution by `claude/glm-5.3`.
PF-R10 is removed only as a development prerequisite: this ROS-free planning
unit uses deterministic contract fixtures, while SIM-R1 integration and PF-R7
retain their real perception acceptance gate. SIM-R1-5 already passed, so its
production state machine is frozen rather than reassigned.

## Acceptance

- All decision-complete functional, negative, repetition, build, cleanliness,
  and failure-evidence gates in the exact plan must pass.
- Invalid/stale/mismatched policy outputs emit no motion intent and return a
  stable asserted reason; no silent fallback is permitted.
- Every failed case is retained before rerun using the plan dump matrix and
  `.cursor/rules/debug-evidence.mdc`.
- Fixture-only evidence cannot close any end-to-end integration or perception
  acceptance item.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| SIM-R1-2 | `claude/glm-5.3` | accepted SIM-R1-1 and TCIG-7 frozen inputs | `88ae2db` | ROS-free exploration policy/coordinator and hard gates; no state-machine rewrite | Exact plan gates 1-7 and complete dump matrix | 3x focused pytest, full planning pytest, packages-up-to build, static forbidden-import checks | Passing commit, eng note, evidence manifest and retained failure bundles |

## Risks

- The primary workspace is dirty from concurrent work; the owner must use a
  clean isolated worktree and must not absorb unrelated perception changes.
- Later ROS integration may expose interface defects. That does not justify
  bypassing correlation or identity gates in this pure layer.

## Pointers

- `docs/plans/sim_r1_2_glm53_parallel_planning.md`
- `docs/plans/sim_r1_production_orchestrator_exploration.md`
- `.cursor/rules/debug-evidence.mdc`
- `docs/agents/discuss/2026-09-10_1524_tcig-7-atlas-identity-g1.md`
- `docs/agents/discuss/2026-09-10_1534_sim-r1-5-ros2-orchestrator-g2.md`
