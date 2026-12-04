# 2026-10-26 -- Representative measurement boundary review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed 21c8b696 harness and saved representative_b0_rerun.json, no execution. Six measurement gaps prevent formal A7/A8/I2 claims: local writer ROI rather than isolated ROS; post-drain timing and READY without target join; unmatched current-binary on/off states rather than b33 pairing; round instead of ceil P95; background CPU not recorded; delta correctness not tied to measured target. Fixed return0 and aggregate-only JSON also prevent reliable gate/recalculation. Preserve diagnostics and stop full matrix. Request measurement fixes and behavioural tests before further product optimization or attributing regression to JSON/GIL.

## Pointers

- /tmp/elfin-occ-block-incremental-g4a-g2/scripts/g3/occ_representative_gates.py @ 21c8b696
- docs/status/evidence/occ_owner_b1/occ_block_incremental_g4a_g2_20261026/representative_b0_rerun.json
- docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4a-g2.md
- /tmp/elfin-occ-dual-backend-plan/docs/plans/OCC_BLOCK_INCREMENTAL_G4A_G2_20261026.md @ bcaa8821
