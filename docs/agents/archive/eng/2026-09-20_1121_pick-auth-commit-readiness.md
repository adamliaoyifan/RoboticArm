# 2026-09-20 -- Pick-authorization commit/merge readiness

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

The pick gate is verified, but the worktree is not merge-ready. Three
uncommitted lineages share files, and two modified modules import untracked
helpers. Do not commit `debug2026`. Split before any push to `origin/master`.

## Pointers

- `docs/status/evidence/pick_authorization/2026-09-20_sim/manifest.json`
- `src/luggage_planning/luggage_planning/pick_authorization.py`
- `src/luggage_gazebo/luggage_gazebo/eval_dump_identity.py`
- `src/luggage_perception/luggage_perception/segmenter_ingest.py`
