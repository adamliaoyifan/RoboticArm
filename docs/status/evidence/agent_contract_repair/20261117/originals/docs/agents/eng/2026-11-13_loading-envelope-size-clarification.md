# 2026-11-13 -- Measured size and residual envelope excess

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
