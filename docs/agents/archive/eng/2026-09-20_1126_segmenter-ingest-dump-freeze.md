# 2026-09-20 -- Segmenter ingest and identity-frozen dumps

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Segmenter ingest now snapshots the optional task epoch onto each preprocessed
RGB frame, `SegmenterOutput` carries that epoch, and every publish path
including the 1 Hz stats timer serializes one assembled record. Eval
`wait_yolo_boxes` scans the stats ring; `YOLO_NOT_READY` dumps freeze that
gated record instead of a later overlay latch.

## Changed

- `src/luggage_perception/luggage_perception/segmenter_ingest.py`
- `src/luggage_perception/luggage_perception/semantic_segmenter.py`
- `src/luggage_perception/scripts/semantic_segmenter_node.py`
- `src/luggage_perception/test/test_segmenter_ingest.py`
- `src/luggage_perception/test/test_semantic_segmenter.py`
- `src/luggage_perception/test/test_segmenter_stats_rate_limit.py`
- `src/luggage_gazebo/luggage_gazebo/eval_dump_identity.py`
- `src/luggage_gazebo/luggage_gazebo/eval_metrics.py`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
- `src/luggage_gazebo/test/test_wait_yolo_boxes_ring.py`
- `src/luggage_gazebo/test/test_yolo_not_ready_dump_identity.py`
- `src/luggage_gazebo/CMakeLists.txt`
- `docs/architecture/perception_architecture.md`
- `docs/architecture/sensor_data_pipeline.md`
- `docs/hardware/real_deployment_pickup_control.md`

## Verification

- `python3 -m pytest -q src/luggage_perception/test/test_semantic_segmenter.py src/luggage_perception/test/test_segmenter_ingest.py src/luggage_perception/test/test_segmenter_stats_rate_limit.py src/luggage_gazebo/test/test_eval_metrics.py src/luggage_gazebo/test/test_wait_yolo_boxes_ring.py src/luggage_gazebo/test/test_yolo_not_ready_dump_identity.py`: 98 passed.
- `SensorPreprocessor` has no `current_box`. `stats_publish_hz` remains `1.0`.
- not run: Gazebo `pack_to_full` (plan: not scored this generation).

## Result

- outcome: pass (worktree dirty at `8ec1b33`; not a task commit)
- Async dump writer deferred until freeze tests are the default dump path.

## Pointers

- `.cursor/plans/Async dump freeze-6a25f2cd.plan.md`
- `docs/architecture/perception_architecture.md`
- `docs/hardware/real_deployment_pickup_control.md`
