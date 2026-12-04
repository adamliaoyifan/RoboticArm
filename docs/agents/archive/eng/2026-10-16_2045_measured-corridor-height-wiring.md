# 2026-10-16 -- Wire measured swept-corridor height

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed native portal endpoint diagnosis. Commit 804ef849 adds focused corridor_height helper: actual attachment/world oriented payload extents define conservative swept XY footprint; intersect measured world OCC AABBs, derive required TCP height from highest intersecting top and existing margin. Feed anchor ladder without changing contact target or attachment; record ids/height. Far-away high columns excluded. Full certification unchanged. Tests cover offset/rotation, empty corridor, unrelated obstacle, actual producer anchor raising with unchanged goal/G. 63 checks and build pass.

Exact saved world_scene_cycle01 scene replay through production helper selects four collided columns, top .88, required TCP Z 1.1771861670899473. Offline geometric result only; no new simulation or complete place proof. Next full measured simulation on installed revision, then remaining functional gates and performance. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/corridor_height01/manifest.json`
- `docs/status/evidence/placement_prior/g1/corridor_height01/replay.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/corridor_height.py`
