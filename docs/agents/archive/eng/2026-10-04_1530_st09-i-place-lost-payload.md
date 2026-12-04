# ST09-I G2 run15b PLACE_LOST_PAYLOAD cause

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- worktree: `/tmp/elfin-st09-converge-i`

## Summary

Run15b `PLACE_LOST_PAYLOAD` is the pre-leg vacuum gate on the unloaded
`return` leg after a successful detach. The Gazebo box fell about 64 mm
onto the planned slot, bounced under 6 mm, and was still at the slot
center when the driver aborted. Pose verification never ran.

## Pointers

- `docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run15b_20261004/`
- `/tmp/elfin-st09-converge-i/src/luggage_gazebo/scripts/place_smoke_driver.py`
