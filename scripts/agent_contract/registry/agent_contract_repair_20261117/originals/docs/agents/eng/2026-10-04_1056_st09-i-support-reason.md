# 2026-10-04 -- support=n/a was a missing field

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I

## Summary

The DetectLuggage string printed `support=n/a` because it read
`PipelineResult.reason`. That attribute does not exist. The fit reason
is on the support object, or on the box when the hold_track gate skips
the estimator.

## Evidence

Probe: `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_detector_probe_support_na_20261004/result.json`

Measured frames: `support=ok`, `sides=1.0`, `support_input_points=14400`.
Hold-track frame: `support=DETECT_SUPPORT_STAMP_MISMATCH`, `gate=hold_track`,
`sides=None`, `raw=hit`.

run6: `g2_single_box_run6_20261004`, fail `DETECT_FULL_GEOMETRY_REQUIRED`,
detect-stage replay `capture_complete=true`. G3 not run.

Commits on `integration/st09-converge-i-prep`: `b55d2db`, `c172052`,
`9a2b9ac`, `63292c7`, `a00f36a`.
