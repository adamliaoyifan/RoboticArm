# 2026-11-20 -- G7 LiDAR fusion acceptance EVAL g7 (startup gate refusal)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: f262b70b5648e1605514fde184bd7bd88176bd02
- generation: 7
- plan_revision: 76285d8a7eff76d7181d44a6c08d7c13d9b3193a
- started_at: 2026-11-20T21:38:00+08:00
- completed_at: 2026-11-20T22:15:00+08:00

## Summary

Read-only g7. CP0 7478/7478, CP1 261+285, CP2 STARTUP_READY (rgbd_lidar).
coverage1 REFUSED at the recorder admission gate before any product driver
launch: CAPTURE_PREHISTORY_RECORDED_SHORT — five topics spanned only
8.25-8.36 sim-s vs the required 10 within the 90 wall-second budget, while
the simulation advanced 24.65 sim-s (RTF 0.591): sensor publishers came up
~16 sim-s into the window (startup sequencing gap under rgbd_lidar, not RTF
starvation, not product behavior). Unscored; zero seeds/boxes; failure
window PRODUCT_DRIVER_NOT_STARTED; original3 never launched
(not_evaluated). Retained measured signals from the passive window: livox
78 INTEGRATED receipts with cumulative free_keys 1,929,798 + hit_keys 702
(LiDAR path produces real map updates); d555 receipts remain zero-key in
all generations g5/g6/g7 (sensor-specific counter semantics, engineering
question). Official lidar_evidence judge: not_evaluated (requires started
case). Post-hash 7478/7478; 0 residuals; no retry/edits.

## Requirement

Q-20261120-4 per docs/plans/G7_LIDAR_CAPTURE_ACCEPTANCE_20261120.md.

## Pointers

- docs/status/evidence/g7_lidar_capture_repair/20261120/claude_eval/REPORT.md
- Thread: docs/agents/discuss/2026-11-20_2036_g7-lidar-capture-claude.md

## Pitfalls hit

- The prehistory gate measures RECORDED topic span, not sim elapsed: a
  healthy RTF with late sensor bring-up still fails it. Diagnose with
  metrics-trace sim span vs bag topic first/last stamps before assuming
  performance problems.
