# 2026-10-05 -- Three-box opening layout scan

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The placement solver, not a hand-written pose, produced the carryon, standard, carryon candidates. The twelve closest carryon slots with endpoint IK all completed portal to slot and back at fraction 1.0. The selected layout puts both floor boxes near the opening and stacks the third carryon on the standard. A plan-only route replay of the first slot then failed on staging to portal at fraction 0.431, so Attempt 2 was not started.

## Pointers

- `/tmp/elfin-st09-converge-i/scripts/st09_i/three_box_layout_scan.py`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_layout_20261005/frozen_layout.json`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_layout_20261005/route_replay.json`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
