# 2026-09-20 -- Gazebo smoke for segmenter ingest identity

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Unscored `pick_retreat` n=3 on exclusive `ROS_DOMAIN_ID=7` after ingest +
stats-epoch + dump-freeze. All three trials YOLO-ready with
`seg_stats_yolo_ready.generation` equal to spawn generation and matching
instance ids. No `YOLO_NOT_READY`, so freeze-bundle `capture_complete` was
not live-evaluated.

## Verification

- Health: one `/clock` publisher (`clock_bridge`); preprocessed colour 14.95 Hz;
  YOLO 15.2 Hz; `stats_json` ~2 Hz in a 4 s sample. Not the dual-clock /
  1 Hz YOLO contamination signature.
- `pick_retreat --n 3 --use-vacuum`: detect/plan/retreat/pick 100%;
  `yolo_ready_rate` 1.0; spawn→YOLO mean 0.75 s.
- Trial identity: gen 2/`pickup_box_0001_carryon`, gen 4/`pickup_box_0002_standard`,
  gen 6/`pickup_box_0003_large`.
- `scripts/stop_sim.sh` then residuals none.
- `YOLO_NOT_READY` freeze path: `not_evaluated`. Success dumps still latch a
  later stats stamp (~8–9 s) in `frame_meta.seg_stats`; generation on that
  latch still matched spawn.

## Result

- outcome: pass (worktree dirty at `8ec1b33`; not a task commit)
- Live gate: epoch on rate-limited stats is sufficient for `wait_yolo_boxes`.
  Failure-dump freeze remains unit-tested only.

## Pointers

- `docs/status/evidence/segmenter_ingest_dump_freeze/2026-09-20_sim/manifest.json`
- `docs/status/evidence/segmenter_ingest_dump_freeze/2026-09-20_sim/scored_summary.json`
- `docs/status/evidence/segmenter_ingest_dump_freeze/2026-09-20_sim/health.json`
