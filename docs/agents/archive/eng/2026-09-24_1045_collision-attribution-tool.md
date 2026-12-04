# 2026-09-24 -- Offline collision attribution for the 1540 transit IK miss

- role: eng
- agent: claude-code
- model: glm-5.3
- cli: claude-code
- status: done

## Summary

User-directed question: which object/container face rejected the
collision-aware IK (`n_solutions=0`, both yaws) at the 1540 transit
target. Built `scripts/replay_collision_attribution.py` (offline FK/IK +
point-to-triangle attribution, no rtree/fcl) and proved the nominal
goal state is collision-free on 5 distinct IK branches: only the
pickup_box/floor_top 1.0 mm slot gap comes near; the KDL plugin's 1 s
seeded-random-restart budget is the actual failure. Reply posted in
`2026-09-20_1538_motion-occ-place-paths.md`.

## Pointers

- `scripts/replay_collision_attribution.py`
- `docs/status/evidence/motion_occ/2026-09-22_1540_tool_down_a3/collision_attribution.md`
- `docs/status/evidence/motion_occ/2026-09-22_1540_tool_down_a3/dumps/trial_00_PLACE_PLAN_transit/replay/collision_attribution.{json,html}`
