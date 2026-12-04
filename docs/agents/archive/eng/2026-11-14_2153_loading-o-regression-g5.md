# 2026-11-14 — Latest O three-box regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-O-REGRESSION
- base_revision: 4b66f98d520960320d906d3c0cfb1302fa2f87ed
- started_at: 2026-11-14T21:56:09.346269+08:00
- completed_at: 2026-11-14T22:17:42.869282+08:00

## Summary

Generation5 current shared-runtime regression, full model native2cm O floor/floor/stack.

## Requirement

Frozen generation5 plan; no application edits or map-age policy change.

## Changed

Evidence only. Runtime4b66f98d/build85; original O27 remains distinct.

## Verification

Production simulation.py with --start --three-box --capture-physics
--capture-suction-inputs; exact argv captured in plan and root manifest. Completed:3terminal COMPLETE,all functional/contact/stack gates pass;
86scenes/3certificates; clean teardown. Read-only review_job.py --suffix28 and
review_departure.py --output .../departure_audit28.json exit0. Exact argv/inputs
in plan, root manifest and REPORT.md; corpus extract04/verify04 pass4cases.

## Result

PASS finite latest-O regression at4b66f98d520960320d906d3c0cfb1302fa2f87ed.
Enclosure separately box3+0.094194mmFAIL, historical issue remains open.
Parent active; Gcross-box age decision pending. No product edits.

## Pointers

- docs/plans/LOADING_S3_O_REGRESSION_G5_20261114.md
- docs/agents/discuss/2026-11-14_1706_loading-s3-o-regression-g4.md
- docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28/
