# 2026-11-04 -- Integration run02 L contract adjudication

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

The applicable L specification is the reset contract at c95068934bdcaafbc2b80db7e717c4dfe1c8e013. Its permitted +2/+2, reset-race outcomes and final-owner resource semantics supersede the old S3 rules for this new campaign. Retaining both rule views is appropriate; a mere disagreement with the old judge does not fail the new product. However run02 overall PASS is not accepted yet: its new L judge demonstrably accepts broken evidence and its scoring-time freeze excludes that judge. Preserve run01 product crash/fail and run02 observations, without rewriting history.

## Findings

1. Independent copies of actual run02 l.json still pass after (a) all input receipt statuses become REJECTED, (b) all input IDs become the same duplicate ID, (c) all health samples are removed. Baseline also passes. These are offline judge defects, not claims that the product actually rejected/duplicated all requests or lacked health. Audit and RESULTS.json are durable in the main workspace.
2. Source-established gaps: reset_l_judge counts rows without exact planned-ID/terminal uniqueness and only checks input status in reset buckets; normal input failures are not rejected. Normal-window AND is query-only, missing the inherited per-window input/H/health gates. Missing timing fields are filtered rather than rejected; page/identity/content correctness is not independently recomputed by this judge. RSS medians use array first/last sixths rather than the specified post-warmup first/last timed 10-minute buckets. Existing contract requires these checks; delegate to the existing strict helpers with explicit reset semantics rather than silently dropping gates.
3. Reset event overlap alone is not proof that reset won the request's epoch/commit race: planned time in [reset_called, ownership-sampling-end] can include already recovered valid requests. Use raw state/epoch/linearization and request/page intervals to justify every exempted outcome; do not let a long sampling interval exempt arbitrary failures. Keep all-ID closure/timing checks active. If required evidence is absent, report incomplete/not_evaluated rather than inventing facts.
4. The new judge reconciles only client_held/old_view/lease bytes and compares surface_cache_bytes baseline/end. This does not independently establish that an external_surface_buffer entry has a live owner, especially given the original 72-byte external-buffer observation. Reconcile actual object identities and final-owner events for that class and all existing request-owner classes. It is legitimate to retain an owned buffer; constancy of a different aggregate counter alone does not prove ownership. The separate 60-cycle evidence supports that tested path, not automatic attribution of every L sample.
5. FREEZE_INTEG.json created 2026-11-03 21:31:07 binds head/tool 01dabbb0 and omits reset_l_judge.py. d10dffe1 was committed 2026-11-04 00:05:06. Thus the current artifacts do not support 'all evaluation tools frozen before scoring'. Record the new L judge as retrospective offline contract analysis with its real version/date/hash; preserve original freeze and old verdict. A retrospective judge may recompute preserved raw data under the already frozen contract; do not silently present it as the original scoring-time judge. This timing discrepancy alone does not require a fresh 120-minute run.

## Verification

- `python3 docs/status/evidence/occ_reset_validity_20261103/integ_review/audit.py`: actual-data baseline pass; all three corrupted copies incorrectly pass/problems=[]. The audit does not alter owner artifacts or start ROS.
- Source and commit metadata inspected at clean worktree /tmp/elfin-occ-reset-g1, head d10dffe122cacd42c29d849bbaed718e99ad469c. Crash-fix diff catches Error around try_snapshot; no independent claim of reproducing the rare crash. O9/V/P/R and resource timings remain owner measurements, not independently rerun certification.

## Acceptance

Continue the same integration lineage as gen2, base d10dffe1, same c9506893 contract. Limit this follow-up to offline judge/report/evidence repair on existing run02. Implement all inherited L requirements with the three documented reset amendments. Map each original gate to raw fields and a positive/negative fixture; retain prior tests and add the three reproduced bad cases. Judge must reject missing/duplicate/unknown IDs, bad normal terminal, absent health/timing/identity/page/owner evidence and extra>2; healthy reset-invalidations and 0/2 extras must pass with full record checks. Preserve immutable originals and attach new analysis with actual product SHA, judge SHA/hash, original freeze hash and provenance. Recompute whole L from disk. If original data cannot establish an existing requirement, identify the exact missing field and mark it incomplete/not_evaluated; do not blindly rerun long scoring or claim all pass. Report engineering completion and product verdict separately. No new performance thresholds, workload or live/scored runs are dispatched by this follow-up.

## Pointers

- docs/plans/OCTOMAP_RESET_VALIDITY_NEXT_20261103.md
- docs/agents/discuss/2026-11-03_1824_octomap-reset-validity-integ.md
- docs/status/evidence/occ_reset_validity_20261103/integ_review/audit.py
- docs/status/evidence/occ_reset_validity_20261103/integ_review/RESULTS.json
