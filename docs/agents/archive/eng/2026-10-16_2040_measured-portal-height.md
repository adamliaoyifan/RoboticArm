# 2026-10-16 -- Occupied portal height diagnosed on unified scene

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed correct measured world scene injection. world_scene_cycle01 at 409c54c7 now refuses portal goals during planning with payload/snapshot-cell contacts (-27), rather than accepting an obstacle-omitting route. Full place remains unsuccessful. Exclusive sim stopped after 85.52 s and domain 7 confirmed empty.

Native offline replay on exact saved carrying scene reproduces original portal collision at TCP z .977186. Measured obstacle top .88 m plus measured box height and existing .05 m margin yields TCP z 1.177070; this and +.05/+.10 m variants all have IK and clear whole-arm endpoints. Final box goal and G unchanged. This is not path certification. Source audit shows factory never supplies corridor_surface_max, so default .15 m lift ignores occupied corridor height. Next derive corridor height from intersecting measured world columns and swept payload footprint, preserve existing margin/goal/G, and validate full route. No performance claim; goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/world_scene_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/world_scene_cycle01/portal_height_probe/rows.json`
- `docs/status/evidence/placement_prior/g1/world_scene_cycle01/portal_height_probe/native.log`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/route_producer.py`
