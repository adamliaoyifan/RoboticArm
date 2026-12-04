# 2026-11-14 -- Placement order notification and present policy

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User asks whether loose three-box arrangement and lack of deepest-first stacking
mean ComputePlacement is unsuitable; explicitly notification only, continue the
original plan. Read-only source review at63dba44c. No scoring change or experiment.

Current _candidate_sort_key lexicographically prioritizes lower support_layer_z,
then deeper center, route clearance, corridor hint,score,stable ID. Thus depth
cannot make a higher stack outrank a feasible lower support candidate. This is
floor-first then depth-within-layer, not user's deepest stack first then outward.

The scalar compactness term is1-peak/inner_h, rewarding low height; it is not an
XY adjacency/gap/packing-density objective. This establishes a policy mismatch,
not the cause of every observed gap. Full trajectory refusal, candidate truncation,
map/volume evidence and envelope clearance may also influence accepted poses;
the exact viewed example was not identified/replayed in this review.

O witness14 deliberately requests floor,floor,stack for functional acceptance;
it proves those actions and actual support, not production compactness/ordering.
Do not tune generic perception or erase collision evidence to alter the layout.

## Next review boundary

Keep existing S2 recovery work first. Later placement-policy change must be a
separate reviewed plan with candidate ranks,task mode,map identity/native grid,
selected pose and alternative rejection/trajectory reasons preserved. Define the
deep-region/height-capacity and adjacency objective before tuning weights; pure
weight adjustment cannot override the current primary lexicographic support key.
No production threshold or new default was selected here.

## Pointers

- src/luggage_packing/luggage_packing/placement_solver.py:_candidate_sort_key
- src/luggage_packing/luggage_packing/placement_solver.py:compactness calculation
- src/luggage_packing/luggage_packing/placement_query.py
- docs/architecture/placement.md:Scoring (flatten first)
- docs/status/evidence/loading_tolerance_go/20261114/O_PROFILE_REGRESSION_14_REPORT.md
- docs/plans/LOADING_TOLERANCE_GO_EXECUTION_20261113.md
