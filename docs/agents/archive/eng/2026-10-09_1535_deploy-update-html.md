# 2026-10-09 -- Deploy update layout HTML

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Moved the pickup platform with the pedestal, keeping the original 1.0 m
offset along world +X. Wrote an orbitable HTML of the container, pedestal,
pickup, and arm. The pedestal does not intersect the container or the pickup.

## Pointers

- `src/luggage_description/config/scene_tf_deploy_update.yaml`
- `docs/status/evidence/base_container_tf/2026-10-09_deploy_update_reach/scene_layout.html`
