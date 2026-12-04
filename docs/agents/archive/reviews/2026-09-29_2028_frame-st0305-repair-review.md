# 2026-09-29 -- ST03–ST05 repair review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Changes requested at f1d4e92ca408ad6d216a5889129a2a2df910641b. Four stage suites (373 cases), contracts and baseline pass. Migration has 14 pending and no failures/errors. Five measured counterexamples expose four residual defects: dual-transport revision rollback, coupled sensor/geometry occupancy, stale-contact planning before admission, and hardware snapshot timestamp loss. Original scenarios improved, but the accepted ST06 prerequisite is not established. No production or lifecycle edits, simulator or hardware runs.

## Pointers

- `docs/status/evidence/frame_migration/ST03-ST05-repair-review-20260929/summary.md`
- `docs/status/evidence/frame_migration/ST03-ST05-repair-review-20260929/remaining-probes.json`
- `docs/status/evidence/frame_migration/ST03-ST05-repair-review-20260929/regressions.json`
- `docs/status/evidence/frame_migration/ST03-ST05-repair-review-20260929/manifest.json`
