# 2026-10-08 -- Keep the three path mechanisms

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Recorded the live per-segment Cartesian path, `TrajectorySelector` /
`SelectPlacePath`, and `route_producer`, including design purpose, logic,
and acceptance evidence. All three stay in the tree. Pack keeps the
per-segment path.

## Pointers

- `docs/status/path_selection_mechanisms.md`
- `docs/architecture/placement.md`
- `plan/2026-10-05_st09-i-g3-attribution-plan.md`
