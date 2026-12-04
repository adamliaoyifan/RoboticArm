# 2026-11-14 -- Actual mixed-input TF refusal diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S5-MIXED-TF-DIAGNOSTIC
- base_revision: 4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9
- started_at: 2026-11-14T23:26:47+08:00
- completed_at: 2026-11-14T23:29:45+08:00

## Summary

One non-scored, no-cargo-action mixed sensor startup records actual self-mask
reasons before any processing repair or new scored job.

## Requirement

Distinguish exact-TF arrival timing from payload/format/other refusals using
original per-cloud status and bounded raw input evidence.

## Changed

Evidence only; production4c6dd4dc, stable package build86.

## Verification

STARTUP_READY; seven finite evidence gates pass; stable package/root hashes.
The first claim command used an incorrect guessed timestamp filename and failed
before any job; the actual created2326 thread was then claimed successfully.

## Result

34 LiDAR and 16 optical statuses all FILTERED. No TF-refusal witness, so timing
cause is not_evaluated; not a product repair or mixed cargo qualification.
Parent active. Next one-box loaded-stage diagnostic, not another blind full run.

## Pointers

- docs/plans/LOADING_MIXED_TF_DIAGNOSTIC_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_tf_diagnostic_01/
