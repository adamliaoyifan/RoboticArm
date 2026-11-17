# 2026-10-29 -- Fusion breakdown result review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed FINAL_REPORT, current integration timing scopes, and an archived index3 Stages frame. This is a bounded evidence review, not independent rerunning of all tests. d0d3913949ccc966f680e24b58ecfbbcf6599b51 provides useful attribution: representative median frames are ApplyBatch dominated, while the early frames determining 30k P95 have substantial costs in both ApplyBatch and BlockBatch. No product code changed in this review.

Baseline four pairs compare probability tree SHA, receipt counters and identity only; content_compared=false. Candidate Off/Stages twelve pairs also compare ROI/Surface content. Thus the statement that all sixteen pairs compare content needs qualification. Baseline and candidate Off both measure about1.01–1.06s P95 here; the older campaign's764–805ms is not a paired regression comparison. Its absolute difference remains unexplained.

For reported 30k r0 index3: total1050.1ms, apply481.1ms, block416.9ms. Holding everything else fixed, even eliminating apply entirely leaves569.0ms; eliminating block entirely leaves633.2ms. These are single-frame illustrative bounds, not whole-window P95 predictions. Optimizing only one side cannot be assumed sufficient for the500ms reference target.

Recommendation: one isolated official lazy_eval batch-update experiment first, then a separate contiguous-block storage experiment if warranted. Measure full frame including inner-node propagation/pruning and RSS; retain all rays, endpoints, probability updates and snapshot semantics. Do not attribute all ApplyBatch to OctoMap because it includes old-value lookup and mutation generation. copied_cells stays roughly constant while BlockBatch drops sharply; this motivates investigating per-mutation lookup/write work but does not establish its exclusive cause. Remainder0.1–1.6ms does not justify prioritizing destruction optimization. No new gates or implementation task dispatched.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_fusion_breakdown_20261029/run01/FINAL_REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_fusion_breakdown_20261029/run01/stages/campaign_report.json`
- `docs/plans/OCC_FUSION_BREAKDOWN_G1_20261029.md`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/observer.cpp`
