# 2026-10-16 -- Prior ready, actual offset chain not yet verified

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn was progress through a measured/reverted counterexample. This turn implements bounded observation IK alternatives in3966d683: actual seed, four J6/J4 +/-pi seeds, legacy fallback; unique solved goals go through MoveIt/full certification under existing route budget. Eight behavioural tests pass. coverage_branch01 completes all observations including lower goal6.510s versus saved94.104s timeout case (single functional comparison, not performance campaign). Twelve depth frames accepted; unknown31.713%. Prior still refused deep-column choices.

Exact admitted-volume audit finds3 hypothetical payload-clear goals and native rigid-tool/payload checks find first measured grasp clear at all3, second blocked. Same snapshot solver has457 geometric candidates; useful positions are beyond first8. d830324c ranks a bounded2048-candidate pool using measured active unknown/occupied voxel prefix sums and configured margin before slot truncation. Original order retained inside clear/blocked groups; blocked candidates remain fallback; explicit targets unchanged; native32-pair and full-route checks unchanged. Fourteen focused tests and planning build pass. Offline ranking457 candidates takes~3.4ms (diagnostic, not benchmark).

ranked_prior01 actual prior READY with8 choices,5.170s; chosen c017_004_f0_h0/C056_037 adopted, measured vacuum attach succeeds. Complete place fails NO_FEASIBLE_ROUTE: both staging IK endpoints rejected for b-payload versus elfin_link1/link2 collisions. More importantly, planned G has lateral x0.03198973m, but planning_request attachment translation has x1.14e-7,y2.01e-8m. Direction/provenance and pick generation must be traced before claiming correct offset transfer. Existing sim caller narrows suction_candidates; underlying typed build_pick may still produce center grasp. This is a hypothesis to verify, not a concluded fix.

All own sims stopped, dedicated domain empty. CORE/F1-F3 and paired performance remain incomplete. Next inspect exact build-pick boundary and measured attachment path; preserve selected grasp identity and actual transform, then rerun full pick-offset/place chain. Do not substitute READY/vacuum attach for complete functional acceptance.

## Pointers

- `docs/status/evidence/placement_prior/g1/coverage_branch01/stage_summary.json`
- `docs/status/evidence/placement_prior/g1/coverage_branch01/payload_ranking.json`
- `docs/status/evidence/placement_prior/g1/coverage_candidate_probe01/native.log`
- `docs/status/evidence/placement_prior/g1/ranked_prior01/grasp_chain_audit.json`
- `docs/status/evidence/placement_prior/g1/ranked_prior01/cycle/trials.jsonl`
- `docs/status/evidence/placement_prior/g1/ranked_prior01/dumps/box_00_paths/planning_request.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `3966d683`
- `d830324c`
