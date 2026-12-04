# 2026-10-29 -- OCC Tail Distribution Correction

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Independently recomputed 30 scored write-return-to-observed-READY samples per group from preserved raw. Nearest-rank P95 index is 29 (1-based): b0 920.485ms, b20 1014.221ms. Newly reported 853/948ms are both index28, not the frozen P95. Do not discard startup/tail samples post hoc. Publication intervals do not isolate encoding/apply CPU cost; bounded stage instrumentation remains the already-authorized next step, not additional experiments.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/REVIEW.md`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
