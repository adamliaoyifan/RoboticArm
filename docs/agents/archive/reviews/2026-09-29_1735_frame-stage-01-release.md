# 2026-09-29 -- ST01 generation 2 release

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User-directed ST01 completion: resolved the queued source scope into 90 explicit
SHA-256-pinned WIP files, preserving ST00 source identities. Committed the exact
CPU/Humble build/import plan as 7725d7f, superseded generation 1 and dispatched
generation 2. Snapshot feature attribution is inferred from existing owner notes;
it does not close Cursor feature certification or authorize a master merge.

## Pointers

- `docs/agents/discuss/2026-09-29_1726_frame-stage-01-g2.md`
- `docs/status/evidence/frame_migration/ST01-20260929/plan.md`
- `docs/status/evidence/frame_migration/ST01-20260929/source-snapshot.json`
- `7725d7f`
