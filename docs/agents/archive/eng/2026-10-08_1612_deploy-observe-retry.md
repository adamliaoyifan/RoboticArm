# 2026-10-08 -- Deploy observe retry

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Retried `scene_tf_deploy` after moving the observe camera over the
platform. YOLO then saw the box. All three place attempts died on
transit IK `error_code=-31`. Packed 0. The checked-in
`deploy_pickup_observe` joints still look at world `(0, -1)`.

## Pointers

- `docs/status/evidence/scene_tf_deploy_max_boxes/2026-10-08_carryon_retry/suite.json`
- `docs/status/evidence/scene_tf_deploy_max_boxes/deploy_observe_joints.yaml`
