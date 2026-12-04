# 2026-10-05 -- Retreat exit probe

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The geometric exit is not a Cartesian retreat. Collision off and collision on both stop at fraction 0.556, 111 mm short of the exit. No retreat builder was added. Once a same-branch chain reaches that empty exit, the candidate stops as `RETREAT_TARGET_MISSING` instead of enumerating other headings. Attempt 2 stays blocked.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_slot64_classify_20261005/retreat_probe.json`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_slot64_classify_20261005/shared_exit.json`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
