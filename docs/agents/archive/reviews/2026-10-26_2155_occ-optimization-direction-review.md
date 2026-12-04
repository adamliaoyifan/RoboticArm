# 2026-10-26 -- Refocus review on OCC write, query and incremental updates

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User requested review of prior advice before further divergence. No task metadata, acceptance thresholds or product code changed. Recommendation: distinguish short optimization feedback from final certification. Claude's deliverable is the existing OCC's write/query/incremental performance with unchanged occupancy facts, not a general-purpose replication platform or repeated diagnostic campaigns. Preserve concrete harness corrections (actual query boundary, same target identity, proper percentile, same inputs and background accounting), but batch them into one maintained runner rather than new harnesses. Direct work is measured maintenance hotspots, existing dirty-set reuse, unchanged object reuse and query/write interference. Process isolation is a means, not an additional product goal.

Necessary correctness remains single-writer facts, complete dirty dependencies, no mutable snapshot aliases, target identity/freshness, bounded memory and safe reference lifetime. Large fault/restart matrices, broad regression and backend comparison belong to final acceptance, not every optimization iteration; do not interpret postponement as permission to ship without them. b33 relative 10 percent is the current regression guard, not by itself a calibrated planning cadence target; changing it requires explicit decision, not rebranding predecessor costs as deployed baseline. Proposed next loop: one corrected same-input representative profile, stage-level hotspots, focused fix, focused correctness plus representative comparison. No new claim of GIL causality or request to exhaust full matrices.

## Pointers

- /tmp/elfin-occ-dual-backend-plan/docs/plans/OCC_BLOCK_INCREMENTAL_G4A_G2_20261026.md @ bcaa8821
- docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4a-g2.md
- docs/agents/reviews/2026-10-26_2151_occ-write-budget-ruling.md
