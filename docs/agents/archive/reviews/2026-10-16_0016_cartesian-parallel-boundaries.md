# 2026-10-16 -- Cartesian experiment parallel boundaries

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Bounded Cartesian development may proceed independently of Claude's reported
timing reconciliation, occupancy-request comparison and execution/RTF diagnosis.
This decision does not authorize additional online runs or alter either task's
existing acceptance criteria.

## Boundaries

- Use separate worktree, branch, build and install trees. Keep legacy Cartesian
  as the default; introduce an opt-in class rather than replacing it globally.
- Do not change scene construction, occupancy semantics, attachment geometry,
  collision policy, handoff timing, release behavior or execution tolerances in
  the Cartesian experiment.
- Treat shared adapter instrumentation as an integration boundary: preserve
  Claude's timing schema and reconcile adapter changes before integration.
- Pure development and tests may run concurrently. Performance measurements
  must not compete with another simulation or heavy workload on the same host.
  A separate ROS domain does not isolate CPU contention.
- Freeze exact requests, scenes, robot and attachment identities, budgets and
  revisions for paired experiments. Do not compare different obstacle scenes
  or carry fixes from one side into only one experimental condition.
- Offline edge experiments need not wait for release or handoff repairs. An
  online end-to-end claim requires both the planner and execution prerequisites
  plus a separately authorized integration gate.
- Missing faithful Cartesian failure fixtures means not_evaluated for the
  recovery experiment, not substitution with PORTAL_TRANSIT failures.

## Pointers

- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/agents/discuss/2026-10-14_1143_master-pack-baseline-g3-online-integration.md`
