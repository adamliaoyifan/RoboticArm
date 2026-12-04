# 2026-09-20 -- Commit ingest, dump freeze, and pick authorization

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Landed `870c1ff` on `master`: segmenter ingest/epoch stats, identity-frozen
eval dumps, measured-height pick authorization, and catalog WDH out of live
perception. Left cargo-map integrate and `debug2026` uncommitted.

## Pointers

- `870c1ff`
- `src/luggage_perception/luggage_perception/segmenter_ingest.py`
- `src/luggage_planning/luggage_planning/pick_authorization.py`
