# 2026-10-27 -- OCC G4-A overnight and progress review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed a17152e3 source/evidence and the user's later progress table, including separate fusion revision 15b36cf7. Reproduced an accepted INTEGRATE_VIEW that leaves a READY replica with the new identity but stale block contents: a second empty index refresh erases the transaction dirty set. The same repeated-call structure invalidates the reported 0.3ms derived-maintenance timer. Local facade medians, object-lifecycle fault exercises, and independent fusion timings must not be combined into a whole-system PASS. A8 already has a recorded baseline ruling; G4-B remains unadmitted. One tiny offline witness only; no ROS, simulation, product edits, or performance campaign.

## Pointers

- docs/status/evidence/occ_owner_b1/occ_block_incremental_g4a_g2_20261026/review_a17152e3/REPORT.md
- docs/status/evidence/occ_owner_b1/occ_block_incremental_g4a_g2_20261026/review_a17152e3/probe_refresh_export.py
- docs/status/evidence/occ_owner_b1/occ_block_incremental_g4a_g2_20261026/review_a17152e3/probe_result.json
- docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4a-g2.md
- a17152e33a56a4a5dcbae37a8767849059a82299
- 15b36cf7a9e738be5e37a92ad5dae203bababdda
