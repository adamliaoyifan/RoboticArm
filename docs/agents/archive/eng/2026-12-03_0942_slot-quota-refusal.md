# 2026-12-03 -- Single-box return cause and 32 slot conditions

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The 2026-12-03 single-box run stopped at `return_pick_ready` with `CANONICAL_CARGO_REQUIRES_CANONICAL_CONSUMER`. The 32 placement-slot credits are a separate ledger: 27 stopped on `INSUFFICIENT_FULL_ALLOWANCE` after atlas IK passed, 1 was certified, and 4 were never opened after `FIRST_CERTIFICATE`.

## Pointers

- `docs/status/evidence/post_place_fusion_audit/20261203/single01/manifest.json`
- `docs/status/evidence/post_place_fusion_audit/20261203/figures/slot_quota_32.png`
- `docs/status/evidence/post_place_fusion_audit/20261203/figures/slot_quota_32.json`
