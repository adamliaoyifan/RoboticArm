# 2026-10-12 -- Placement score and IK branches

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Empty-floor scores all tie at 1.0, so the grid order picks the deep
corner and then the next cell. Transit failed on a wound joint-4
cartesian branch and a hull-invalid joint-space path; a nearer IK
branch exists. Traverse IK -31 missed a solution 1.31 rad from the start.

## Pointers

- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_height_pack/placement_analysis.md`
- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_height_pack/analyze_placement.py`
- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_height_pack/ik_branches.json`
