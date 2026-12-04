# 2026-09-24 -- Adaptive atlas lift

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Atlas sampling now caps the same-column carry at container_link tool z 1.55, climbs from a lower connected cell when that lift does not fit, and refuses tool-down contacts at or above 1.70. Place retreat uses the same cap in the retreat frame. The empty-load rebuild passed the layer gate; two builds shared fingerprint `a9d81038e540f834b0863d7f0a7935e3b3a2c41673ea6f3fe86dc1241e50e5bd`. Reachable cells are 788 empty, then 469 / 433 / 363 for the three payload sizes. iz7 is connected on 43 cells and is not part of the gate. iz8–9 have no REACHABLE cells.

## Pointers

- `src/luggage_planning/luggage_planning/reachability_wavefront.py`
- `src/luggage_planning/scripts/reachability_atlas_builder.py`
- `src/luggage_planning/data/reachability_atlas/s20_container_collision_aware.yaml`
- `docs/status/evidence/atlas_adaptive_lift/2026-09-24_run5/`
