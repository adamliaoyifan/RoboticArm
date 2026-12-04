# 2026-09-24 -- Atlas runtime integration (config + gates + seed chain)

- role: eng
- agent: claude-code
- model: glm-5.3
- cli: claude-code
- status: open

## Summary

Four-commit atlas integration per the approved plan: shared yaml config,
placement hard-reject+rank hook in solve_placement, motion IK seed chain
with deterministic offline refine and FK-verified joint-goal queue,
launch/runner/driver evidence wiring. Offline 548+117 green. Smoke24
placed a box end-to-end (err_xy 8.5 mm); scored A1 fails at trial-0
transit on the hull sweep of the planned path. Root cause of the goal
class pinned: GT attach hangs the box 5 mm low + 8 mm lateral -> nominal
slot goals 3.5 mm inside the floor (target_z_lift_m compensation).

## Pointers

- docs/status/evidence/motion_occ/2026-09-24_1520_atlas_a1/GATES.md
- docs/status/evidence/motion_occ/2026-09-24_1515_atlas_smoke24/
- src/luggage_planning/config/atlas_runtime.yaml
- src/luggage_planning/luggage_planning/atlas_runtime.py, offline_ik.py
