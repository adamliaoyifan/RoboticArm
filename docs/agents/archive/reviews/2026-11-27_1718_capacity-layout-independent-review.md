# 2026-11-27 -- Independent capacity layout and evidence-hook review

- role: reviews
- agent: codex-prefilter-impl
- model: gpt-6
- cli: codex
- status: done

## Summary

Independently reviewed root-owned O3 layout ordering, certified-candidate trace,
prefilter scheduling and post-release evidence recording. Found and reproduced
one medium-severity candidate-expiry credit/accounting issue; notified owner.
No product edits. All 34 focused tests pass; these tests did not cover the new
late-prefilter counterexample. Area-band selection retains floor/support/depth
priority and arrival-order independence for the exercised permutations.
The receipt recorder retains static geometry for both temporal outcomes.

R1 is now closed after independent verification of root's fix at
`a100f0936105ba2ebc5ceb100f27537d7ced1dfb`. The unchanged original probe now
makes six endpoint calls for six credits after a delayed prefilter and excludes
the expired candidate from Atlas. Eight focused tests pass, including request
expiry and cancellation controls. Original failure evidence remains intact.

## Pointers

- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/REVIEW.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/review_deadline_probe.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/review_manifest.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/layout/review_deadline_fix_manifest.json`
- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/plans/2026-11-27_capacity-geometry-efficiency-cleanup.md`
