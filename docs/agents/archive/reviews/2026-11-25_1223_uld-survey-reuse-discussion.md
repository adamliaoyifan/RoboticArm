# ULD entry survey and reuse discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design recommendation for discussion, not an implementation or live release: use reusable authoritative structural geometry (P3), an instance/session-specific entry survey granting bounded verified-free regions (P2), then incremental observations and targeted recovery (P1). Do not require all active cells to become free or observed before every plan. Static structure can be reused by validated geometry identity; empty-space authority requires current instance/pose/calibration and disturbance/expiry checks. Current P2 explicitly does not restore active authority across restart; any persistent-authority extension needs a separate lifecycle design.

The112/192 payload/voxel overlaps do not yet establish unknown as the dominant cause. Trace implicated voxel provenance before claiming that observation will restore carry. Current P1 triggers placement-only unknown needs; carry collision does not automatically trigger P1. A future carry observation request must distinguish unknown-only obstruction from occupied/structure and preserve actual scene/attachment identities, bounded motions and fresh full native validation.

## Recommendation

Prefer one bounded empty-ULD survey per entry/session, amortized across the loading sequence, with a small pose/identity check and incremental updates. A single pose or a historical scan cannot guarantee whole-interior clearance. Plan from supported space and request only observation that could unblock viable current-box routes. Camera/robot full swept volume, approach and retreat matter, not only box occupancy. Evaluate survey+prepare+recovery+execution total time rather than survey duration alone; no unmeasured thresholds adopted.

## Pointers

- `docs/architecture/observation_priors.md`
- `docs/status/evidence/g12_atlas_review_audit/20261125/REPORT.md`
- `docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/REPORT.md`
