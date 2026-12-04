# 2026-10-07 -- Online portal target rejection

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of user-reported results; no independent artifact audit or simulation. Reported commits ddd1eb2 and 42f80e3 correct certification scene isolation and occupancy conversion for placement and grasp. The production occupancy-only collision negative control now demonstrates rejection, not merely geometric inclusion. Two captured-request Select replays select slot 141 in about 28 s and certify ten legs in about 0.20 s. This covers that saved request only.

The new online second-box failure is unresolved: PORTAL_TRANSIT returns GOAL_STATE_INVALID for several candidates and Select exhausts 180 s. No contemporaneous PlanningScene was captured. A target joint vector alone cannot establish collision, joint-limit violation, or scene contamination. Do not equate these five errors with the cause of every candidate failure or the full budget exhaustion without a stage tally.

Next scope is boundary capture and comparison, not placement reordering or longer budgets. First compare the saved successful request with the new online request: measured dimensions, attachment, starting joints, map content, candidate poses/order and effective model/configuration identity. Check recorded target joints against effective variable bounds and goal constraints; do not normalize revolute angles without model and controller semantics.

Before another full replay or online run, capture the actual scene used at PORTAL_TRANSIT submission (world objects, transforms, attached objects, ACM, robot start state), complete goal/path constraints, request identifiers and revisions. Failure capture should be bounded to the first representative target rejection and distinct signatures. A scene fetched later must not be represented as the exact scene of a concurrent planning request.

Use that captured target and scene for production state-validity diagnosis, recording contact pairs and bounds results. If the state is valid, inspect planning goal constraints, state/scene synchronization and model identity. Then replay the failed boundary before the complete Select. No scored or n=3 run is justified by the current incomplete failure evidence.

## Pointers

- `docs/agents/reviews/2026-10-07_0903_st09-scene-repair-review.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- Reported commits: `ddd1eb2`, `42f80e3` on `integration/st09-converge-i-g3-fix`.
- Reported evidence suffix: `g3_twobox_rehearsal_20261007b/goal_state_invalid.json`.
