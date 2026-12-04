# 2026-10-26 -- Retain OCC total write budget and optimize within C1

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed 4ba0af11 three-arm harness and frozen bcaa8821 scope. Retain b33 total-write budget; predecessor index costs have never been accepted as an exempt production baseline. Choose derived-maintenance optimization already authorized under C1, not a new task or relaxed hook-only budget. Three-arm P95 differences do not uniquely attribute per-stage cost. Require actual spans and dirty-set reuse, not merely moving redundant work to background.

Remaining harness gaps recorded without executing it: no worker tail drain/close or receiver/CPU accounting, raw sample list discarded in saved JSON, unspecified deployment chamfer/outside-cross profile, fixed percentile index for arbitrary samples. Diagnostic regression preserved; full acceptance still unproven. No source edits, tests, ROS or simulation performed.

## Pointers

- 4ba0af11c54f4f69b11f8efb1241646cebeccd4d
- /tmp/elfin-occ-block-incremental-g4a-g2/scripts/g3/occ_a8_b33_pairing.py
- /tmp/elfin-occ-dual-backend-plan/docs/plans/OCC_BLOCK_INCREMENTAL_G4A_G2_20261026.md @ bcaa8821
- docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4a-g2.md
