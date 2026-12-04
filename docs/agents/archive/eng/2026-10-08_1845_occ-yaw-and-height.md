# 2026-10-08 -- Occupancy outline yaw was the planning slot

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The deploy `placed_occ_attempts.png` outlines used the planning-slot yaw.
The settled Gazebo body is a quarter-turn from that slot, and the measured
occupancy follows the settled body. The figure was redrawn from
`box_pose_after_drift_wait`. A second figure shows unknown, occupied, and
free on the same map.

## Pointers

- `scripts/render_occ_height_states.py`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/st09_pack_compare/2026-10-08_scene_tf_deploy_r2/placed_occ_attempts.png`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/st09_pack_compare/2026-10-08_scene_tf_deploy_r2/occ_height_states.png`
