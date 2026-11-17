# 2026-11-13 -- Commit current-route docs and hardware archive

- role: eng
- agent: cursor
- model: composer
- cli: cursor
- status: done

## Summary

Committed the current-route documentation set and the hardware/context archive
buckets. Left retired plan and migration-gate archives on disk only. Ignored
production build/install/log trees in `.gitignore`.

## Changes

- Rewrite `docs/CONTEXT.md` / `docs/README.md` to the joint-operation route.
- Add `docs/hardware/README.md`; move 2026-09 Orin/ThinkPad notes to
  `docs/archive/hardware/`.
- Archive pre-route `CONTEXT_20260904.md`; update `docs/archive/README.md`.
- Update `docs/architecture/README.md`, `production_orchestration.md`, and
  `frame_interfaces.json` (F14 atlas deploy_update sources).
- Ignore `build-production/`, `install-production/`, `install-mo/`,
  `log-production/`.

## Out of scope

- `docs/archive/plans/**`, `docs/archive/status/**` (deferred).
- Source-tree and unrelated dirty files.

## Pointers

- `docs/CONTEXT.md`
- `docs/README.md`
- `docs/hardware/README.md`
- `docs/archive/hardware/`
- `docs/archive/README.md`
- `docs/architecture/README.md`
