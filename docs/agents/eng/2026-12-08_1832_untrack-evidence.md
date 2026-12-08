# 2026-12-08 -- Untrack evidence files

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- revision: 271f4b9542dacbdab0348929336ce16e2694095d

## Summary

Removed the 20 still-tracked files under `docs/status/evidence` from the index and left them on disk. `.gitignore` already ignores `docs/status/`. The current tree tracks none of that directory. The 721 MB tarball committed in `3661a468f` remains in earlier history.

## Pointers

- `.gitignore`
- `docs/status/evidence/`
