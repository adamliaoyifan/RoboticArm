# 2026-10-05 -- Reverse egress retreat

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Place retreat now follows the entry corridor in the unloaded scene: `slot_upper`, `slot_approach`, `portal`, then `staging`, each a Cartesian `RETREAT`, and `home` as joint `RETURN`. The geometric exit is no longer a retreat target. On the captured slot 64 release, `slot` to `slot_upper` reaches fraction 1.0. `slot_upper` to `slot_approach` stops at fraction 0.833 with collision checking off and on, 8.9 mm short of a pose that still refines inside 2 mm. The chain stops there. Attempt 2 stays blocked.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_reverse_egress_20261005/classification.json`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_reverse_egress_20261005/reverse_segments.json`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
