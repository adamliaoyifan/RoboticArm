# 2026-11-20 -- Retreat g2 review: native attribution accepted, geometry metrics invalid

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Verified33 manifest entries. R0/R1/R2/R4/R5 native evidence supports the culprit object's influence on the archived request; no new native/live call performed. Keep g4 FAIL and old collection Result intact. Do not accept unconditional repair decision_ready or quoted geometry clearances.

Directly reproduced a dimensional error in g1_g2_geometry.py tri_set_distance: both branches use np.linalg.norm (distance), then return sqrt(distance). Analytic point(.2,.2,.04) versus triangle[(0,0,0),(1,0,0),(0,1,0)] should yield0.04m but returns0.2. Thus reported0.187m and ceiling/endwall minima are invalid. Edge fallback uses nearest vertices rather than closest edge; point sampling and approximately120 trajectory samples cannot establish body clearance lower bounds. Do not repair claimed physical clearances merely by squaring reported numbers.

Body-cell script checks sampled vertices/27 box points and downsamples trajectories to approximately150 configurations; attached payload only at two leg endpoints. Shape-local rotation and mesh scaling are omitted in that script. Zero sampled-point hits is not full solid-body intersection exclusion. Distance helper also substitutes the origin when a mesh file is missing. These methods do not satisfy G2's full-body checks/controls.

blocked_volume_runs uses active && state!=free; unknown and occupied match only for the SAME active voxel set and extents. Replacing initial declared-free with unknown can add full-height runs throughout unseen space, not identical observed columns. G5 is source-level rationale with an unexecuted control list, not evidence of prepare acceptance/reselection. Any initialization repair must establish sufficient measured free space for a legal prepare plan, honest observation-insufficient refusal otherwise, and no late collision-model surprise within its tested scenario. Do not equate safety-by-earlier-refusal with usable packing capability.

## Acceptance

Preserve accepted native attribution and withdrawal of hull constants. Next engineering scope must first qualify diagnostic geometry with analytic positive/negative/edge/intersection controls or reuse native collision queries; retain missing raw-return attribution. For initialization candidate, run actual preparation on observed-free, unknown corridor, occupied culprit and realistic initial-observation fixtures, record resulting map/scene and native verdict plus at least one legal candidate. Missing real observation coverage is a not_evaluated outcome, not permission for a new scored run. No product changes approved/executed in this review.

## Pointers

- docs/status/evidence/retreat_feasibility/20261120/reviews_g2/distance_control.py
- docs/status/evidence/retreat_feasibility/20261120/reviews_g2/distance_control.json
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g2/g1_g2_geometry.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g2/g2_bodies_vs_cells.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g2/g5_repair_decision.json
- src/luggage_planning/luggage_planning/placement_prior/volume.py
