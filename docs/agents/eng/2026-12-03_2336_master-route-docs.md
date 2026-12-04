# 2026-12-03 -- Align project docs to the master route

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Brought the architecture index, cargo, placement and orchestration contracts up to master's December scheme, and corrected the orientation pages that still described segmented routing and the old install prefix. Simulation now documents canonical search, builtin 1cm, top_fresh and EIT* V2. Hardware search-mode remains legacy unless set explicitly. Canonical mode is recorded as selected, not as a passed qualification.

## Pointers

- `docs/CONTEXT.md`
- `docs/architecture/README.md`
- `docs/architecture/workspace_layout.md`
- `docs/architecture/connection_backends.md`
- `docs/architecture/placement.md`
- `docs/architecture/cargo_grid.md`
- `docs/architecture/production_orchestration.md`
- `src/luggage_planning/README.md`
