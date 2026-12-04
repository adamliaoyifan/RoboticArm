# 2026-11-13 -- O regression and recorded connection diagnostic

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Production full-model O regression at9f0e64af completes two floor boxes but fails
third stack prepare with SEARCH_INCOMPLETE. Source unchanged, failure captured,
teardown clean. Subsequent six-call immutable-scene diagnostic does not support
a simple equivalent-J5-winding remedy; no product/perception behavior was changed.
S2, three-box qualification at this revision and the parent goal remain open.

## Requirement

Continue the existing O-first tolerance/active-view lineage. Unique pre-pick
association may accept changed IDs, but only with measured geometry/image evidence
and no competing match. Do not substitute a nominal run for triggered recovery,
or simulation reference for hardware calibration.

## Verification

- Exact production simulation command is frozen in the O regression plan.
  Root INCOMPLETE, two actual terminal COMPLETE actions, no third dispatch.
  Prepare times51.063/123.745/297.475s, third carry-connection265.856s.
- `audit_run.py o_three_box_06 --output .../boundary_action_audit.json`:
  hashes pass, selected acquisitions3/3 complete, functional_action_contract=false.
- `review_sampled_containment.py ...`: boxes1/2 PASS_SAMPLED9/23 samples;
  third not carried. No hardware/continuous physical qualification claim.
- `review_recorded_contacts.py ...`: no recorded loaded-box or robot pair;
  captured-topic scope only. Root teardown0/residuals[], source drift[].
- `replay_route_winding.py --input .../o_three_box_06 --output .../route_winding_01`:
  six terminal responses, original3 DEADLINE/equivalent shift3 DEADLINE;
  all23 links FK-equivalent, exact model/scene,17 artifact hashes pass,
  worker stopped/native exit0,7.7MB retained,30.715s total.

## Result

Read-only diagnosis at9f0e64af57d5ce66a3be11eac021dd814b0db2da. First8 local
searches lack place branches; ninth yields both ends, then opening/inside
connections exhaust budget. Recorded local collision samples are rejected
pick alternatives, not causal proof for missing place branches. Two abandoned
connection requests lack recorded responses: preserve the capture gap and fix
late-result instrumentation before using another whole run to diagnose them.
Do not increase budgets, relax scene, modify generic perception or install a
J5 shortcut based on these observations. Full route/connectivity diagnosis and
active-view acquisition/association continuation remain required work.

## Pointers

- `docs/status/evidence/loading_tolerance_go/20261113/O_PROFILE_REGRESSION_06_REPORT.md`
- `docs/status/evidence/loading_tolerance_go/20261113/route_winding_01/manifest.json`
- `docs/agents/discuss/2026-11-13_1933_loading-s2-o-profile-regression.md`
- `docs/agents/discuss/2026-11-13_1958_loading-s2-route-winding-diag.md`
- `docs/plans/LOADING_S2_RECORDED_ROUTE_WINDING_DIAGNOSTIC_20261113.md`
- `docs/agents/reviews/2026-11-13_1944_loading-view-association-boundary.md`
