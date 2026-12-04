# 2026-10-16 -- STEP-TOPK self-collision replay videos

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Replayed the six round-3 routes that MuJoCo rejects as self-collision.
No planner or validator code was changed. A separate script sets the stored
joint samples into MuJoCo v3 and writes video.

All six contacts recur at the original sample index and body pair, at
0.10–0.18 mm. The asset cache file list was unchanged, and the temporary
scene directory was removed. No Gazebo.

## Pointers

- Videos: `docs/status/evidence/step_topk/self_collision_replay/2026-10-16_0015_a5b4daf/README.md`
- Script: `research/step-bpp-topk/scripts/topk/replay_self_collision.py`
- Source probe: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_234845_a5b4daf/`
