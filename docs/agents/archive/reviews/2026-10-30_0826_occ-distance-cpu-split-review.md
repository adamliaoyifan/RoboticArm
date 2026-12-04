# 2026-10-30 -- Distance CPU split review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read cpu_split.py, cpu_split.json, pair_timing.py and the latest engineering reply. Independently recomputed five per-sample residuals from preserved JSON; no workload or campaign rerun and no product edit.

Reported median thread CPU is 69.473ms: search 25.427ms, arithmetic 23.397ms, preparation 8.431ms, results 3.510ms. Search and arithmetic are comparable large buckets; their per-sample difference is 1.763-4.228ms. This evidence does not isolate flatnonzero, argsort or heap operations individually or prove their exclusive dominance.

Three evidence qualifications:

1. The published 8.708ms unaccounted value is median(total) minus sum(bucket medians), not median of per-sample residuals. Actual residuals are 7.690, 8.483, 8.171, 7.956, 8.491ms; median 8.171ms. Preserve the original report and distinguish these two summaries. Raw buckets cannot independently prove nonoverlap without their instrumented source boundaries.
2. Compared with the previous uninstrumented 57.1ms median, measured total is higher by 12.373ms (21.7%). Runs are not an interleaved instrumentation ON/OFF pair, so call this observed difference, not precisely isolated probe cost. Bucket costs/shares include perturbation and are directional only.
3. cpu_split.py imports a mutable working-tree current module and sets _BUCKETS; current source no longer contains the probes. The script alone cannot reproduce nonzero buckets now, and no instrumented source hash/patch is in the report. Preserve the existing instrumented patch/source if recoverable and its bucket boundaries; otherwise explicitly mark historical probe implementation unavailable. Do not recreate an assumed historical probe or silently rerun/overwrite the result.

Practical decision: this is enough to consider one local search-overhead experiment, not another broad profiling campaign. Review the concrete replacement and its ordering/budget invariants before choosing it. The measured search bucket also contains hierarchy work, so do not call the whole 25ms removable sorting/heap cost. Preserve the failed leaf-batching implementation separately; the next experiment must compare against 6f759022 without inheriting that extra speculative arithmetic. Frozen-clock exact results/visit counts, advancing-clock checks, radius/equal-flat ties, and bounded memory remain required. Measure actual gain without probes on the same fixed input before spending b0/b20 representative runs; no automatic full-matrix or product binding.

Remaining B blockers remain distance256 P95 and missed schedules; latest propagation P95 alone is not a whole propagation gate pass. This review does not authorize simulation or relax thresholds.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_leaf_batch_20261029/cpu_split.json`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_leaf_batch_20261029/cpu_split.py`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
