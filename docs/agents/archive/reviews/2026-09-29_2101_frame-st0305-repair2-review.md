# 2026-09-29 -- ST03–ST05 second repair review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Changes requested at 20048a5a7004f5f06bb99c568b0d04cfe4bbd796. All four prior findings pass replay; 389 stage cases and contracts pass, baseline 50/50, migration 14 pending without failures/errors. Newly measured P1: v2 surface normalization drops map_revision, so a matching placement request against admitted revision 10 is rejected as stale against revision 0. Preserve map identity through normalization and test callback-to-service continuity before ST06 prerequisite acceptance. No production or lifecycle edits, ROS graph, simulator or hardware actions.

## Pointers

- `docs/status/evidence/frame_migration/ST03-ST05-repair2-review-20260929/summary.md`
- `docs/status/evidence/frame_migration/ST03-ST05-repair2-review-20260929/remaining-probes.json`
- `docs/status/evidence/frame_migration/ST03-ST05-repair2-review-20260929/regressions.json`
- `docs/status/evidence/frame_migration/ST03-ST05-repair2-review-20260929/manifest.json`
