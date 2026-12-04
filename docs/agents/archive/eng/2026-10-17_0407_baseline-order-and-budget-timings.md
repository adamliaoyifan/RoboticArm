# 2026-10-17 -- Baseline candidate coverage and missing timing repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn made progress by capturing a complete baseline response. This continuation performs an offline exact-CDR audit: baseline has 519 candidates and contains the previously successful prior box target at exact pose/semantics index 62. Only 15 candidates were attempted (504 untried); index 62 was not attempted. ComputePlacement server boundary took 0.060424 s and Select 58.643118654 s. Candidate row elapsed times total 45.6936 s; the residual cannot be relabeled as any specific stage. Seven rows report NO_FEASIBLE_ROUTE, seven CARTESIAN_FRACTION, one PLANNING_BUDGET_EXHAUSTED. This establishes coverage/ordering as a concrete investigation direction, not a causal speedup result or geometric infeasibility proof. Historical prior and baseline runs differ in revision and are not a scored pair.

Source inspection identified why the captured failure's stage_timings is empty: the inter-candidate budget guard returns before attaching timing attribution. Behavioral regression first fails with missing stage_timings, then passes after adding the same attribution used on the normal terminal path. Commit 2f16b6dd retains timings on this refusal without changing policy/budget/order. All 66 route-producer tests pass; luggage_planning build passes. No live run, service, simulation or motion this turn. CORE and goal remain incomplete; original functional and hardware gates and frozen paired evaluation are unchanged.

## Pointers

- `docs/status/evidence/placement_prior/g1/baseline_order_audit01/audit.py`
- `docs/status/evidence/placement_prior/g1/baseline_order_audit01/result.json`
- `docs/status/evidence/placement_prior/g1/baseline_order_audit01/test_before.log`
- `docs/status/evidence/placement_prior/g1/baseline_order_audit01/test_after.log`
- `docs/status/evidence/placement_prior/g1/baseline_order_audit01/build.log`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/route_producer.py`
