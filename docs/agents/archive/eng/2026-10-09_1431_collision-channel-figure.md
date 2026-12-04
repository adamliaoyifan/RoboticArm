# 2026-10-09 -- Collision channel figure

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Replayed the 28 center-grasp rows whose witness reason is collision and
drew each failing channel's TCP polyline with the link sample that first
reached non-positive clearance.

## Pointers

- `scripts/render_collision_channels.py`
- `docs/status/evidence/base_container_tf/2026-10-09_placement_tasks/figures/collision_channels.png`
- `docs/status/evidence/base_container_tf/2026-10-09_placement_tasks/figures/collision_channels.json`
