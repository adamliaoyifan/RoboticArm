# 2026-10-26 -- Surface memo public alias regression

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed 68e2b98b clean tree. One deterministic tiny offline probe reproduced public export corruption: mutate surface_map_2d height row, next export returns99 and shares the row object. Cached nested mutable dict escapes through mapper; existing40 tests do not establish alias safety. Requested focused fix preserving immutable internal reuse plus independent public mutable exports, six-field tamper and metadata/reset tests, then existing representative comparison. No product edits or performance/ROS/simulation runs. Avoid extrapolating metadata-only benefit to A8; stage costs need same-sample exclusive accounting.

## Pointers

- 68e2b98b32b919b8af092e60d4fdcfdc03f443fa
- docs/status/evidence/occ_owner_b1/occ_block_incremental_g4a_g2_20261026/review_surface_memo_68e2b98b/REPORT.md
- docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4a-g2.md
