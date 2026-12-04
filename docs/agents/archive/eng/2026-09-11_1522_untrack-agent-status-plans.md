# 2026-09-11 -- Stop tracking discuss, status, and plans

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

`.gitignore` now excludes `docs/agents/discuss/`, `docs/status/`, and
`docs/plans/`. Those trees were removed from the Git index only; the files
remain on disk. Architecture, hardware, and `docs/agents` role notes stay
tracked.

## Pointers

- `.gitignore`
- `docs/agents/README.md`
- `docs/architecture/README.md`
