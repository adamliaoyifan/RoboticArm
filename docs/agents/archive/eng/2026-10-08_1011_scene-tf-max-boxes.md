# 2026-10-08 -- Scene TF carryon pack limit

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Headless scene-TF simulation (not deploy) packed 8 carryon boxes that
completed pick, place, and retreat. The loop then aborted on three
consecutive traverse IK failures. The planner did not return `BIN_FULL`.

## Pointers

- `docs/status/evidence/scene_tf_max_boxes/2026-10-08_carryon_release/suite.json`
- `src/luggage_description/config/scene_tf.yaml.example`
- `src/luggage_gazebo/scripts/pack_eval_driver.py`
