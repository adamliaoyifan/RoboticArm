# 2026-12-06 -- Five-box mixed closed loop: exit-lift replay and open-problem summary

- role: eng
- agent: claude
- model: glm-5.4
- cli: claude-code
- status: done

## Summary

Diagnosis only, no product code change (branch HEAD `b07e97e0`, master `f9370ad9` untouched).
Replaying the 85 recorded box-4 stacking requests with only the exit waypoint lowered to the
entry height passes the unmodified local phase for 75 (0/85 as recorded), and the carry leg of
those 75 connects offline through the product aperture router for 68. Root-caused the far-side
unknown band as the shadow of the aperture's +y jamb from the single startup view, confirmed that
lidar integration code is on master but the production profile selects `rgbd` (Diagnostic 52),
and mapped the serial, budget-ungraded carry connection. All twelve open problems, their evidence
status and the pending decisions are consolidated in one document. Two implementation plans for
the exit lift (Python fallback; adaptive stop inside the native checker) were presented and both
rejected by the user, who asked for roof-adaptive behaviour and redirected to these
investigations; no plan is approved.

Follow-up on the user's recollection that the unknown band had been handled before: it had.
Entry survey v2 plus `rgbd_lidar` ran in all 110 runs from 11-25 to 12-01 (unknown about
10.5k, boxes placed, several passes); lidar without the survey made things worse (12-01
prefill01, 3,754 phantom floor cells); from 12-02 every campaign, including the 12-03 5/5
recipe and this one, passed `rgbd` only without the survey, and the reason is not written
down where I looked. The earlier "three ways forward" in the summary document omitted this
mechanism and has been corrected. Whether the residual ~10k unknown of that recipe sits in
the same +y wedge is not verified.

## Pointers

- `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md`
- `docs/status/FIVE_BOX_MIXED_CLOSED_LOOP_20261204.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261205/n5_declared_06/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261205/analysis/box4_route_search/`
- `docs/agents/archive/eng/2026-11-12_2345_three-box-observed-g2.md`
- `docs/status/evidence/search_budget_campaign/20261201/PROBLEMS_20261201.md` (B7)
- commits `5d51f2be`, `b07e97e0` (docs only)
