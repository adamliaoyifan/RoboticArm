# 2026-10-07 -- Scene contract commit and second-box select

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`ddd1eb2` freezes request-scene certification. The production checker rejects a joint state inside an occupancy column and accepts that state with the column removed. Installed `route_producer.py`, `moveit_edge_adapter.py`, and `moveit_state_validity.py` match that commit. Two original-order Selects both certified slot 141. The headless two-box rehearsal placed the carry-on and then exhausted the standard box's 180 s budget. `n=3` was not started. Online `GOAL_STATE_INVALID` joints are saved; the live scene at those edges was not.

## Pointers

- `ddd1eb22b74d230e1216e86857ea099d84a6f600`
- `42f80e3` pick-column follow-up
- `/tmp/elfin-st09-converge-i/tests/st09_parallel/I/test_occupancy_collision_negative.py`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_second_box_select_20261007/summary.json`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_twobox_rehearsal_20261007b/goal_state_invalid.json`
