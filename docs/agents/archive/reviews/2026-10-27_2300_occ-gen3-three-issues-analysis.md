# 2026-10-27 -- OCC gen3 three issue analysis

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Explained the three issue classes from existing evidence. Identical-index
single-cell probe confirms batch miss updates ignore geometry_locked, reproducing
the I3 logodds signature and changing a locked cell to FREE after ten misses.
This is stronger than the unverified ray-selection explanation for this case.
Recounted typed refusal fractions (20.80%/11.51%) and found 25 SEQ_GAP events in
the 1cm zero-box run. A9/I6 remain missing evidence, not a demonstrated resource
failure. No product changes, ROS, simulator or performance runs.

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_boundary_repair_g4a_g3_20261027/review_three_issues/ANALYSIS.md`
- `docs/status/evidence/occ_owner_b1/occ_boundary_repair_g4a_g3_20261027/review_three_issues/probe_locked_miss.py`
- `docs/status/evidence/occ_owner_b1/occ_boundary_repair_g4a_g3_20261027/review_three_issues/locked_miss_result.json`
- `bac01fc838188af715be27c7ab0ecb82cab600c5`
