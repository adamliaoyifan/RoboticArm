# 2026-11-27 -- Placement and operation range

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Source review only. Standalone ComputePlacement passes an optional atlas hook
to shared placement_query; ranking_only_atlas prevents center-TCP prior refusals
from becoming hard placement exclusions. Complete-operation nominal enumeration
calls the shared query without that hook. Once a grasp is bound, preparation
queries rank_bound at the actual release-tool target, sorts within the current
target group by returned branch count, then augments with atlas seeds and native
refinement. Zero seeds is not a hard unreachability proof. Final adoption still
requires full-chain native certification and current-map checks.

Thus production uses operation-range information, but not as a global hard
mask for initial placement enumeration or as an operational-range-weighted
remaining-space score. Remaining rectangle/opening area metrics are geometric
map scores; they do not establish that future cargo can use that space. This is
a limitation relevant to gap tradeoffs, not evidence of an incorrect safety
gate. No product change or runtime test in this clarification.

## Pointers

- `src/luggage_packing/luggage_packing/placement_query.py`
- `src/luggage_packing/scripts/placement_planner_node.py`
- `src/luggage_planning/luggage_planning/placement_prior/requests.py`
- `src/luggage_planning/luggage_planning/placement_prior/task_slots.py`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/atlas.py`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
