# 2026-11-13 -- Move frozen planning records into luggage_planning

- role: eng
- agent: cursor
- model: composer
- cli: cursor
- status: done

## Summary

Renamed the repo-root `st09_contracts` package to
`luggage_planning.planning_contract` and removed the standalone package.
Runtime JSON manifests now live in `config/planning_contract`.

## Result

- Python modules: `src/luggage_planning/luggage_planning/planning_contract/`
- Manifests: `src/luggage_planning/config/planning_contract/`
- `luggage_planning.contracts` remains the orchestration and exploration records.
- C0 contract tests passed. Two ROS-dependent tests were not run under a
  sourced Humble environment.

## Pointers

- `src/luggage_planning/luggage_planning/planning_contract/`
- `src/luggage_planning/config/planning_contract/`
