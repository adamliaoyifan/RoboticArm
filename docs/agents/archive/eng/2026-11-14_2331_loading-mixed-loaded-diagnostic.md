# 2026-11-14 -- One-box mixed input loaded-stage diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S5-MIXED-LOADED-DIAGNOSTIC
- base_revision: 4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9
- started_at: 2026-11-14T23:31:56+08:00
- completed_at: 2026-11-14T23:42:16+08:00

## Summary

Isolate full-job LiDAR output loss in one actual observed cargo cycle; startup
alone had no refusals. No product changes.

## Requirement

Original status reasons and matching input across payload/release/view phases,
with continuous lightweight trace and bounded raw failure snapshot.

## Changed

Evidence-only standalone read-only subscriber and diagnostic scripts.

## Verification

Production4c6dd4dc/build86; observer/rgbd_lidar single-box --start, physics and
selected suction inputs captured. Continuous status/header trace on domain7.

## Result

Single actual COMPLETE; eight finite one-box gates and native bound certificate
pass. Timing cause observed: final raw window89unique original LiDAR inputs and
89exact-time future-TF refusals. Sampled enclosure passes; no recorded forbidden
pairs. Mixed whole-job qualification remains incomplete. Initial continuous
trace01 localhost mismatch preserved; trace02 valid after correction. See REPORT.md.
No source edits allowed during job. Parent remains active.

## Pointers

- docs/plans/LOADING_MIXED_LOADED_DIAGNOSTIC_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_loaded_diagnostic_01/
- docs/status/evidence/loading_tolerance_go/20261114/mixed_loaded_trace_01/

- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_loaded_diagnostic_01/REPORT.md
