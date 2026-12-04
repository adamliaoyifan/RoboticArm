# 2026-10-17 -- Original Cartesian failure scope audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only audit at product revision 269c726be57886c675732e077d8d5fb71a96976d establishes that acquisition req-1a Select succeeded in 10.539 s with a certified eight-leg route, despite its first three Cartesian TRAVERSE attempts returning fraction 0.9833333333333333. Edge 0003 returns fraction 1 with the same reference endpoint position but different portal start joints and approximately pi different reference tool orientation. Thus this historical request is not evidence that centered pickup makes the whole placement infeasible. Preserve the successful full-route baseline when evaluating offsets; do not classify this as an offset-required workload without further evidence. Identical stored goal_q does not establish identical Cartesian requests because reference orientations differ. No runtime launched, no product code changed, and F1/F2/F3/performance remain incomplete. Next action is to connect supported offset recovery to the complete route while retaining the original branch-specific failure, and verify measured seal-patch provenance from the source capture.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_failure_scope01/result.json`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/req-1a/result.json`
- `docs/status/evidence/placement_search_efficiency/campaign_01/fixtures.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
