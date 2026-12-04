# 2026-10-23 -- Remove stale Aug/Sep pick-place evidence and dead status links

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Deleted the small pre-ST09 cartesian/MoveGroup pick-place evidence dirs and the status writeups that still published those numbers or pointed at already-missing `pick_eval_n50_v2` / `pick_eval_vacuum_n10` / `place_smoke_n3` / `place_smoke_empty`. `platform_free_height` (~114 GB) was not touched.

## Pointers

- `docs/status/README.md`
- `docs/CONTEXT.md`
- `docs/status/evidence/`
- `docs/plans/platform_free_height_eng_todo.md`
