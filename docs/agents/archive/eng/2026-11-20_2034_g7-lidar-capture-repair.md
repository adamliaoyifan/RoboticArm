# 2026-11-20 -- G7 capture repair and measured LiDAR handoff

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G7-REPAIR
- base_revision: d8d0a1108bcbd65c2b2fc23af07ce0d0f8ff5835
- started_at: 2026-11-20T20:10:18+08:00
- completed_at: 2026-11-20T20:34:24+08:00

## Summary

Repair all demonstrated capture-consumer defects and qualify actual LiDAR evidence before read-only generation7 evaluation. No engineering live run; old product verdicts retained.

## Requirement

- Existing sensor/view/geometry/admission/search policy unchanged; bounded capture, exact producer/consumer lineage, positive and named-negative official CLI controls, final installed verification and frozen Claude task.

## Changed

- Capture writer/progress and driver callback ownership; reference empty-byte classification; production initial-view snapshots and actual LiDAR lineage audit; focused tests and nearest contracts. Independent units were integrated under this single claim.

## Verification

- Final source f262b70b5648e1605514fde184bd7bd88176bd02:261 installed tests pass;285 install checks pass;15-package build exit0, no concurrent input changes. Official CLI controls22 LiDAR +12 reference pass. Two native ROS executor controls exercise stalled writer progress. Exact logs and failure artifacts retained.

## Result

- Engineering pass at f262b70b5648e1605514fde184bd7bd88176bd02; live LiDAR/product original3 not_evaluated. Frozen evaluation plan and exact commands are prepared for the existing file-based Claude handoff.

## Pointers

- docs/plans/G7_LIDAR_CAPTURE_REPAIR_20261120.md
- docs/plans/G7_LIDAR_CAPTURE_ACCEPTANCE_20261120.md
- docs/status/evidence/g7_lidar_capture_repair/20261120/REPORT.md
- docs/agents/discuss/2026-11-20_2009_g7-lidar-capture-repair.md
