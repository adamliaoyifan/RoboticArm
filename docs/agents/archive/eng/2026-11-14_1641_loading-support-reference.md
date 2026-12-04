# 2026-11-14 -- measured initial support departure

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-SUPPORT-REFERENCE
- base_revision: f8de1f7cab7bc5cb83c965afdab5e573e62f70e7
- started_at: 2026-11-14T16:41:41.424250+08:00
- completed_at: 2026-11-14T17:05:32.930637+08:00

## Summary

Replace numerical equality to configured support by measured initial-reference,
per-vertex non-worsening departure. No sensor tuning or new physical tolerance.

## Requirement

Frozen generation1 plan; retained source/install regression and exact native
job26 positive plus physical-platform/other-obstacle negatives.

## Changed

Shared native header, analytical C++/pytest fixtures and production architecture contract; four owned paths.

## Verification

build71/install71 pass; source01 and installed01 each24groups1446checks/zero fail,error,skip;2677byte comparisons. Native02 exact16box2 cases all pick-valid,6pick/place-valid;72sample lift independently certified/FK-audited;old carry collision4443/other obstacles still refused.

## Result

Component PASS at 7106e0d13a741af578bbe4fdf3bd5c010a58c5f0. Physical three-box not yet rerun; parent goal remains active.

## Pointers

- docs/plans/LOADING_MEASURED_SUPPORT_DEPARTURE_20261114.md
- docs/agents/discuss/2026-11-14_1641_loading-support-reference.md
- docs/status/evidence/loading_tolerance_go/20261114/support_reference/

## Evidence

- docs/status/evidence/loading_tolerance_go/20261114/S3_MEASURED_SUPPORT_DEPARTURE_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/support_reference/acceptance.json
- docs/status/evidence/loading_tolerance_go/20261114/support_reference/commit_audit.json
- Native01 negative preserved; no generic perception or uncertainty change.
