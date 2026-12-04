# 2026-09-20 -- MOTION-OCC occupancy path selector plan

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Product rule accepted: every place-motion planner queries cargo occupancy,
emits multiple occupancy-checked paths, and selects by dimension, safety,
and efficiency. Plan written; not dispatched until committed.

## Pointers

- `docs/plans/motion_occ_occupancy_aware_place_paths.md`
- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
- `docs/agents/discuss/2026-09-20_1446_rs27-occupancy-aware-place-motion.md`
