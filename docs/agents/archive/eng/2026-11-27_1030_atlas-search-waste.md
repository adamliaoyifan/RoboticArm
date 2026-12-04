# 2026-11-27 -- Atlas hints versus actual candidate searches

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Archive-only review of G7 Prepare responses, each SHA checked against the
selection index. Script joins candidate IDs to Atlas bound-release hints,
accounting status, exact recorded positions, and planner events. No product
changes, solver invocations, or live runs. Product revision is
`a876aff658416524b6d6091e62be8cbb4c6b6faa`.

Across 13 preparation responses, 408 native/adopted candidates were recorded.
No native candidate's rank hint reports out_of_bounds. Seed2 box4 contains
13 Atlas-unreachable candidates at 7 exact recorded box centers; all entered
native work and failed NO_PLACE_LOCAL_BRANCH. These are 13/63 of that
preparation's native candidates, not a measured fraction of elapsed time.
The remaining 50 report reachable/marginal yet also fail local checks.
Seed0 box4 contains 44 native candidates at 31 centers, all reachable/marginal
and all NO_PLACE_LOCAL_BRANCH. Several centers have four distinct bound
candidate attempts; this is not four identical solver retries.

Counterexample to a blanket Atlas hard gate: seed1 box1 has one unreachable
rank hint with zero seeds, yet proceeds to CANDIDATE_BRANCH_CAP. The planner
only reaches that branch loop after accepting local evidence. This establishes
local feasibility missed by the sampled hint, not a complete carry route.

Thus searching Atlas-negative targets occurs, but the claim that every grasp
at those box centers is physically unreachable is unproven. Current positive
Atlas hints also do not certify loaded full-arm local paths in the live map.
Repeated finite local failures do not prove impossibility. Prefer cross-target
bound-tool ranking, limited negative/unknown exploration, exact-identity reuse,
and cheap loaded geometry screening; do not treat box centers or zero Atlas
seeds as authoritative hard exclusions. No seconds-saved claim is established.

## Pointers

- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/atlas_search_review.py`
- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/atlas_search_review.json`
- `src/luggage_planning/luggage_planning/joint_operation/atlas.py`
- `src/luggage_planning/luggage_planning/joint_operation/planner.py`
- `src/luggage_planning/luggage_planning/atlas/model.py`
