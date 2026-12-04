# 2026-11-13 -- Measured size and residual envelope excess

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the user's explanation against preserved run 11 evidence without changing perception or planning. The first box's measured dimensions are smaller than the complete simulated collision exterior. This supports undersized geometric input as a contributor to incomplete enclosure. The 5.321607 mm value is residual corner excess after transforming the reference exterior into the conservative envelope frame; it is not the raw size error. Its unique attribution to dimensions alone has not been demonstrated by a controlled decomposition of size, center, pose and grasp transforms.

## Decision

Retain the enclosure defect separately from observed collision and functional completion. Continue evaluating task clearance and original-plan revalidation rather than fitting a generic estimator or introducing a universal 5.32 mm correction. These simulated measurements do not establish real-hardware accuracy.

## Verification

Read the existing report, saved sampled-containment values and the transform/excess calculation. No new experiment or source behavior change was performed.

## Pointers

- `docs/status/evidence/loading_tolerance_go/20261113/O_PROFILE_REGRESSION_11_REPORT.md`
- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_11/sampled_containment.json`
- `docs/status/evidence/loading_tolerance_go/20261113/review_sampled_containment.py`

## Historical provenance

Imported from `docs/agents/eng/2026-11-13_loading-envelope-size-clarification.md`; original SHA-256 `04a66842a035bddf8ae2fb5705c0cc03d52d0bd5fa5e54b2f0a7085e7d2ca2d3`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
