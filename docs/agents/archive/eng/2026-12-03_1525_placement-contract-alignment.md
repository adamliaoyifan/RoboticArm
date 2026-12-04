# 2026-12-03 -- Placement contract alignment

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The placement budget contract now uses one score-field table inside the existing depth and hull-voxel eligibility window. Nominal corners are additional proposals. Promotion gates are split by arm, and the 0.5071 m north remainder is withheld from test and simulation expectations until S0 admission replay labels `y=0.55`. No implementation or simulation was run.

## Pointers

- `docs/plans/placement-budget-improvement-20261203.md`
- `docs/architecture/placement.md`
- `docs/status/evidence/driver_alignment/20261203/capacity03/boxes/layout.json`
