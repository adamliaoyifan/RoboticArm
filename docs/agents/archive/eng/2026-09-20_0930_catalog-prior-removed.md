# 2026-09-20 -- Remove catalog size from live pipeline

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Answered why `stats_publish_hz` exists and how attach Z is chosen. Removed
catalog suitcase WDH from DetectLuggage composition, `match_catalog` snaps,
pickup MoveIt AABB, and pack-eval `ComputePlacement`. Spawn catalog remains
spawn-only.

## Pointers

- `src/luggage_perception/luggage_perception/platform_free_pipeline.py`
- `src/luggage_perception/luggage_perception/top_support_estimator.py`
- `src/luggage_planning/luggage_planning/pickup_collision.py`
- `src/luggage_gazebo/scripts/pack_eval_driver.py`
- `docs/architecture/real_scenario.md`

## Result

- outcome: pass
- Offline pytest: top_support, platform_free_pipeline, box_estimator,
  semantic_integration, pickup_collision, waypoint_generator, pf_g0a,
  segmenter stats (144 tests in those files).
