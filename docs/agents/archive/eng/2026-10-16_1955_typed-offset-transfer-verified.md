# 2026-10-16 -- Typed pick offset transfer verified in simulation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn made concrete progress to READY/adopted prior but exposed lost offset. Source established: simulation caller narrowed candidate list; TypedDriverAdapter omitted suction_candidate_id; BuildMotionSequenceV2 and actual encoder ignored candidates and built centre-based waypoints. Commit8ae8bd39 carries selected ID, validates same-observation candidate, and passes contact/normal into the existing timed encoder and certification chain. Candidate-bearing requests with missing/ambiguous ID refuse instead of centre fallback.13 behavioural tests pass (typed client/service/actual node encoder; missing selection; old typed build; pick certification). Planning package builds. Initial fixture used nonexistent top_surface_z and was corrected to actual top_surface_pose.

Non-scored offset_chain01 at8ae8bd39 completes measured prior adoption and vacuum attachment. Planned box-to-TCP translation[.0470133686184,.0598873443095,.123635470606] versus reported actual[.0470135237192,.0598873731116,.123658325349]; delta[1.551e-7,2.880e-8,2.285e-5]m. This proves lateral offset transfer for one simulation input, not successful place or F1-F3 acceptance. Exact comparison saved.

Place still NO_FEASIBLE_ROUTE: both carrying staging IK endpoints collide b-payload with elfin_link1/link2 in native submission-scene validity (MoveIt error-27). FK with actual G places staging TCP[-.405002,.870008,1.207074] and payload centre[-.357989,.929896,1.083416]m, dimensions~.499x.364x.247m. Fixed opening-centre staging pullback.35m and floor+height+.10m create this target; next independently reproduce full-arm attached-payload contacts and test alternate safe staging anchors before changing route behavior. Never exempt these self-collisions or raise safety thresholds.

All own simulation processes stopped; dedicated domain empty. Goal/CORE remain active; complete target placement, hardware plan-only F2, functional F1/F3 and paired performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/offset_chain01/grasp_transfer_result.json`
- `docs/status/evidence/placement_prior/g1/offset_chain01/staging_geometry_audit.json`
- `docs/status/evidence/placement_prior/g1/offset_chain01/portal_boundaries/portal_00.json`
- `docs/status/evidence/placement_prior/g1/offset_chain01/dumps/box_00_paths/planning_request.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `8ae8bd39`
