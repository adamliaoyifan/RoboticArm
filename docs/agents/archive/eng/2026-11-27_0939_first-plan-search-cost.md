# 2026-11-27 -- First-plan and comparison cost review

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only G7 coverage1 analysis, no product modification or live rerun. Frozen
product `a876aff658416524b6d6091e62be8cbb4c6b6faa`.

The official preparation intervals show13 `certified_layout_score` intervals
total0.113s; the first is approximately0.008s. This measures certified-plan
scoring, not all initial candidate ranking. Before the first solution26.455s,
`placement_candidates` takes1.982s, first candidate scene1.255s,
atlas augmentation1.001s, local paths0.343s, carry connection12.737s,
whole-chain certification1.828s. Carry includes child native calls; do not sum
parent and child intervals. Native requests before that solution include1local,
8connections (7checked/1deadline),45aperture IK (30exact/15no-valid),
5atlas IK and1certification. Counts are calls, not unique candidate positions.

There is an approximately4.798s interval between pickup association completion
and first contact proposal. The source executes initial grouping/ranking and
schedule setup in this area, but separate timings do not attribute the whole
gap. Initial ranking is a profiling candidate, not a demonstrated4.798s cost.
Do not claim all scoring is negligible from the certified-score timer alone.

`SearchSchedule.begin_improvement` assigns half the remaining preparation time
to improvement. Enlarging feasibility budgets therefore also enlarges optional
comparison time. Coverage1 continues556.510s after first solution and reaches
BRANCH_CAP; the half-budget is an upper bound, not its actual stop reason.
This sample's tiny nominal-gap improvement and longer commanded trajectory
justify reviewing budget separation and value of continued comparison. They do
not establish that every subsequent search is useless or that an early-stop
counterfactual preserves capacity. Failures during first-route search likewise
are not automatically avoidable waste.

Suggested order: measure initial-ranking gap; separate first-solution and
improvement budgets; qualify cheap candidate ordering/bounds before expensive
certification; inspect exact endpoint/scene identity reuse and aperture route
attempts. Keep all geometry/safety gates and explicitly measure layout, motion
cost and completed prefixes before claiming improvement.

## Pointers

- `docs/status/evidence/compact_capacity_exploration/20261126/evaluation_g7/audits/coverage1/timing.json`
- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/g7_coverage1_score_tradeoff.json`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`

Reproduction: group preparation[0].intervals by stage and sum end_host_s minus
start_host_s. For first-solution native counts, select native_boundaries whose
start_monotonic_ns/1e9 lies between preparation start_host_s and that start plus
search.first_solution_s. Never add overlapping parent and child intervals.
