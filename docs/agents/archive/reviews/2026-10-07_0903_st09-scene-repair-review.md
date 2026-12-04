# 2026-10-07 -- Scene repair review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review based on the user's report, not an independent artifact audit. No implementation or simulation performed. This note does not dispatch work.

Reported fixes isolate certification from live-scene build order and correct occupancy conversion from container-local columns to world coordinates using floor_z_container and each cell's measured top height. Existing occupancy remains in both load states. Two full ten-leg requests certify in 0.186 s and 0.194 s under the unchanged 2 s budget. This supports closing the reported paired-request timeout defect, not a general reliability claim.

Coverage limitation: testing whether a point lies inside an occupancy column establishes scene geometry inclusion, not rejection by the production robot/payload collision validator. Add a behavioural negative control using a payload or robot state intersecting an occupancy-only obstacle; require a collision rejection with occupancy and a valid matched control without it, with no other collisions. Do not describe the present point-membership test as that stronger regression.

Next bounded step: freeze the repair commit and installed artifacts, then replay the original multi-candidate second-box Select request with its original order and budget, twice from reset scenes. Capture attempted candidates, first failing edge, target joints, per-load-state scene digest, selected route and certification timing. Single-candidate certification does not resolve the earlier multi-candidate GOAL_STATE_INVALID. If it recurs, preserve the exact target and scene for state-validity diagnosis rather than tuning placement order.

After both full Select replays return certified complete routes and the negative control passes, a non-scored online two-box rehearsal is justified. These checks measure this fixture's repeatability, not broad success probability. Online n=3 and S6/S7 remain unsigned.

## Pointers

- `docs/agents/reviews/2026-10-07_0846_st09-route-scene-isolation-review.md`
- `docs/architecture/placement.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- User-reported evidence lineage: `g3_paired_scene_replay_20261007`; repair revision and new artifact path not supplied.
