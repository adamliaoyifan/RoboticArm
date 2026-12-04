# 2026-11-20 -- Snapshot retention repair and G8 freeze

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G8-CACHE
- base_revision: db4e250d5ebb035c4bf4ebe338cac0572aad4b4e
- started_at: 2026-11-20T22:40:54+08:00
- completed_at: 2026-11-20T22:47:10+08:00

## Summary

Reviewed the supplied2GiB fix, closed downstream evidence/resource budgets and qualified native retention plus actual recorded-history consumer. No engineering live run or historical re-score.

## Requirement

- Preserve current topics, product/admission/window policies and g7 expectations; engineering verifies and freezes a new read-only Claude generation.

## Changed

- Recorder cache owner/manifest, LiDAR input budget, native controls and owning documentation. New evaluation plan includes separate memory/disk accounting and finite product gates.

## Verification

-268 installed pytest pass;285 install checks;15 packages build0/no concurrent changes;22 official LiDAR CLI controls pass. Native512MiB control retains8.2s/refuses and actual2GiB retains16s/passes; missing/gap/size still refuse.

## Result

- Engineering pass at 6ec2ab2a7f34e473020b7fcfa16d3bba2e07050f. Live product/capture not_evaluated; EVAL generation8 follows.

## Pointers

- docs/plans/G8_SNAPSHOT_CACHE_REPAIR_20261120.md
- docs/plans/G8_SNAPSHOT_CACHE_ACCEPTANCE_20261120.md
- docs/status/evidence/g8_snapshot_cache_repair/20261120/REPORT.md
- docs/agents/discuss/2026-11-20_2240_g8-snapshot-cache-repair.md
