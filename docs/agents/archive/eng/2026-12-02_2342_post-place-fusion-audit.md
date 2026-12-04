# 2026-12-02 -- Post-place fusion audit

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Tested `feat/canonical-phase-geometry-20261202` at `b7c36f73`. Offline records explain the historical free-space refusal and show the 463-to-427 column change, but the bag gap blocks ray attribution. One live canonical RGB-D cycle accepted the top under `top_fresh` after a single exploration view, then stopped on return because the driver map port is not a canonical consumer. No envelope shrink and no behavior change.

## Pointers

- docs/status/evidence/post_place_fusion_audit/20261203/judgment.json
- docs/status/evidence/post_place_fusion_audit/20261203/p0_live.json
- docs/status/evidence/post_place_fusion_audit/20261203/p0_offline.json
- docs/status/evidence/post_place_fusion_audit/20261203/coverage.json
