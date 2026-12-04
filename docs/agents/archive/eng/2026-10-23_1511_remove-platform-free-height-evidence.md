# 2026-10-23 -- Remove platform_free_height evidence tree

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Deleted `docs/status/evidence/platform_free_height/` (~114 GB). Remaining evidence tree is ~18 GB. Dropped the dead dump pointer in `sim-lifecycle.mdc` and the research README; PF plans and daily notes were left in place.

## Pointers

- `docs/status/evidence/`
- `.cursor/rules/sim-lifecycle.mdc`
- `research/pf_r6_ransac/README.md`
