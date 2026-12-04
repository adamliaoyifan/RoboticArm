# 2026-10-09 -- Deploy-update carry of 20/22/24 inch boxes

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

On `scene_tf_deploy_update`, none of the 489 empty-tool reachable suction
contacts can be reached while carrying a 20, 22, or 24 inch box from the
pickup platform. Cells whose hanging box leaves the 7-face hull are marked
`box_outside_hull` (99 / 170 / 170). Every cell that still fits fails at
`stage_late` with `joint_limit`: the tool-down carry from the pickup to the
aperture centerline has no continuous joint solution inside the ±3.14 rad
base-joint limit. Release and return were not required. Base `4f53c9b`,
worktree dirty.

## Pointers

- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_carry/summary.json`
- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_carry/carry.png`
- `scripts/sample_deploy_update_carry.py`
- `src/luggage_planning/luggage_planning/placement_route_witness.py`
