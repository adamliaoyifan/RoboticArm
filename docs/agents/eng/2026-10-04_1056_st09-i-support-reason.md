# 2026-10-04 -- support=n/a was a missing field

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- completed_at: n/a
- started_at: unknown
- base_revision: unknown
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

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-04_1056_st09-i-support-reason.md`

## Requirement

Exact original requirement not recovered; not_evaluated. Original task/context excerpt follows; no requirement is reconstructed from an outcome.

> The DetectLuggage string printed `support=n/a` because it read
> `PipelineResult.reason`. That attribute does not exist. The fit reason
> is on the support object, or on the box when the hold_track gate skips
> the estimator.

## Result

Original note excerpt; retained as a historical claim, not a new task verdict.

> The DetectLuggage string printed `support=n/a` because it read
> `PipelineResult.reason`. That attribute does not exist. The fit reason
> is on the support object, or on the box when the hold_track gate skips
> the estimator.

## Historical provenance

Imported from `docs/agents/eng/2026-10-04_1056_st09-i-support-reason.md`; original SHA-256 `ba4d3f64dfd0882e64572766637cf6d1448b6e7b108e33200f3af042db968af8`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `base_revision`: unknown. Original field absent; compatible task thread is missing, ambiguous or lacks a unique matching lifecycle event. Git/file times and filename HHMM do not establish lifecycle time/revision.
- `started_at`: unknown. Original field absent; compatible task thread is missing, ambiguous or lacks a unique matching lifecycle event. Git/file times and filename HHMM do not establish lifecycle time/revision.
