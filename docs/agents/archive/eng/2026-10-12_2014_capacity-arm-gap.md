# 2026-10-12 -- Carryon capacity versus arm atlas

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The no-arm flat contract is 51 carryon, one short of its upper bound of 52.
The yaw-180 collision-aware atlas marks 34 of those 51 contacts reachable,
10 unreachable, and 7 unknown. Layers 0 and 1 are fully reachable. Layer 4
is not. The closed-loop inch20 run stopped at 1 because motion aborted,
with feasible cells still left.

## Pointers

- `docs/status/evidence/container_capacity/2026-10-09_a_flat/summary.md`
- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack/summary.md`
- `src/luggage_planning/data/reachability_atlas_deploy_update/`
