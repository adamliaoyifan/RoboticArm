# 2026-10-28 -- Off compare, diagnostic split, surface columns

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Ran the three-step plan under one `surface=true` query sequence. All paired probability trees matched. `f6fca3e5` is faster than `c5e9d5b` on integrate, and 30k still misses the integrate gate. The Detailed cost split failed the 1.10 overhead gate on all four windows, so those times stay mechanism-only. `927d64a9` rebuilds surface columns from stored blocks; four single windows matched the previous column digests and recorded a faster first query. Product acceptance remains open.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_keyset_ab_surface_20261028/run01/AB_REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_keyset_ab_surface_20261028/run01/SPLIT_REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_keyset_ab_surface_20261028/run01/SURFACE_REPORT.md`
- `927d64a9768c716c3dfff24783111bfcf5dadffa`
