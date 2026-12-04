# 2026-10-05 -- ST09 S6 S7 R plan amendment

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Amended the ST09 integration, convergence, and three-box quick-track plans so
candidate-level route failures automatically continue to later placement
candidates, and same-support-layer boxes keep a frozen 0.05 m oriented-footprint
clearance. Stacking exempts only the explicit support parent from horizontal
clearance and retains support, containment, top-clearance, and non-penetration
gates. Production acceptance continues to use online detected dimensions,
current occupancy, and online candidate generation; frozen candidate IDs and
saved trajectories remain diagnostic-only inputs.

## Acceptance

- Before S6 freeze, a behavioural fixture proves candidate A fails and
  candidate B succeeds in the same request without increasing the total budget.
- Same-layer 0.049 m rejects and 0.050 m passes using oriented footprints;
  stack-parent and non-support-box cases have separate observable outcomes.
- S6 runs online `carryon,standard,carryon`; S7 checkers recompute candidate
  attempts, pair gaps, and stack support; R binds the new boundaries into its
  existing fault/64-case matrix without adding redundant live campaigns.
- No production acceptance freezes placement candidate IDs or trajectories.

## Pointers

- `plan/2026-10-05_st09-three-box-quick-track.md`
- `docs/plans/st09_i_finish_execution_20261004.md`
- `docs/plans/frame_migration_st09_parallel_execution.md`
- `docs/plans/frame_migration_st09_planner_convergence.md`
