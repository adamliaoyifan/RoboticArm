# 2026-10-07 -- One pending bit for a release

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

A release is one pending flag plus a predicted box, not five update policies. The confirmed map stays valid until that release. The predicted box certifies retreat and blocks the drop region; it is not occupancy and not a support surface. The next box waits for a later observation that covers the drop. `mark_placed_box` records `measured_source` but has no error-bound confirmation contract, so it does not replace a sensor observation.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/luggage_perception/cargo_volume_mapper.py`
- `/tmp/elfin-st09-converge-i/docs/architecture/placement.md`
