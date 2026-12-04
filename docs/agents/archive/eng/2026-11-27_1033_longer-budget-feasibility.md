# 2026-11-27 -- Longer budgets do not establish reachability

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only review of G7 terminal search accounting. Seed0 and seed2 stop at
SLOTS_CAP (32), with 44/63 local NO_PLACE_LOCAL_BRANCH calls and no terminal
local DEADLINE records. Seed1 stops at BRANCH_CAP (32); 16 local calls are
valid and 30/109 connection calls report DEADLINE. Increasing only the overall
wall deadline does not remove either cap. A larger overall deadline may affect
derived per-call budgets, so this is not a claim of byte-identical rerun behavior.

Longer individual connection budgets are a plausible experiment for seed1,
not an established solution. For seed0/seed2, additional time without additional
search coverage or different seeds has no demonstrated benefit. Absence of a
witness remains bounded-search incompleteness, not physical impossibility.

To determine whether a specific rejected target is salvageable, preserve its
exact scene, bound grasp, target and start state; separate a time-only replay
from a search-coverage replay. Accept only an independently checked complete
route as a planning witness. A failed finite replay cannot prove unreachability;
a planning witness does not establish physical execution or increased capacity.
No replays or scored runs were performed in this clarification.

## Pointers

- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/g7_campaign_summary.json`
- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/atlas_search_review.json`
- `docs/agents/eng/2026-11-27_1030_atlas-search-waste.md`
