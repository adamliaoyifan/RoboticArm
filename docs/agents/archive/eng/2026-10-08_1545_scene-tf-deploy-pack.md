# 2026-10-08 -- Deploy scene pack attempt

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Headless `scene_tf_deploy` on `placement_planner` (`4f53c9b`) packed 0
carryon boxes. Three spawns each ended `YOLO_NOT_READY` and the driver
aborted. The observe camera did not see the suitcase. Placement never ran.

## Pointers

- `docs/status/evidence/scene_tf_deploy_max_boxes/2026-10-08_carryon/suite.json`
- `docs/status/evidence/scene_tf_deploy_max_boxes/2026-10-08_carryon/observe_view.png`
- `src/luggage_description/config/scene_tf_deploy.yaml`
