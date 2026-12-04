# 2026-10-09 -- Corner box reach figure

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Drew the floor-corner poses for 20, 22, and 24 inch boxes on the deploy-update
scene. The suction mark is colored by tool-down reach. The deep −Y corner
stays out of inverse kinematics except the 24 inch box with its long side
along container X.

## Pointers

- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_carry/corner_reach.png`
- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_carry/corner_reach.json`
- `scripts/render_corner_box_reach.py`
