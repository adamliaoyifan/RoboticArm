# 2026-12-07 -- ST-3A configurable queues

- role: eng
- agent: codex
- model: gpt-6-astra
- cli: codex
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3A
- base_revision: 442ac8eb273eeb1523481d7b932e245e36ebbaaa
- started_at: 2026-12-07T16:54:51+08:00
- completed_at: 2026-12-07T16:58:50.705875+08:00

## Summary

Configurable bounded queues; default 2 and refusal semantics preserved.

## Requirement

ST-3A only, capacities 1..64 and STATIC linkage.

## Changed

Eight source files in src/uld_occ_observer; ROS startup parameters read-only.

## Verification

Exact commands and results: docs/status/evidence/lidar_stage3_20261207/st3a/summary.md.
15 runnable tests pass; 4 historical fixture-dependent tests unavailable; clock_sites=4.
Global contract has 10 pre-existing issues in contract.log; git diff --check passes.

## Result

Pass at 8d2b39917377b57bf7a8cfe53cf0d5203f83fc06, with permitted historical-fixture exclusion.

## Pointers

- docs/agents/discuss/2026-12-07_1653_lidar-stage3-st3a-observer-queue.md
- docs/status/evidence/lidar_stage3_20261207/st3a/summary.md
