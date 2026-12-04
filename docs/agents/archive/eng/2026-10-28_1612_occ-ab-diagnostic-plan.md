# 2026-10-28 -- Occupancy compare, split, and surface plan

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Wrote the execution plan for an Off comparison of `c5e9d5b` and `f6fca3e5` under one `surface=true` query sequence, then a later `OccupancyDiagnostic` cost split, then a separate Surface scan change. No product code or measurement was run. The plan is proposed and not dispatched.

## Pointers

- `docs/plans/OCC_AB_DIAGNOSTIC_SURFACE_20261028.md`
