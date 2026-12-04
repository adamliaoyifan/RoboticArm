# 2026-11-14 -- measured-support full-model O regression

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-O-REGRESSION
- base_revision: 7106e0d13a741af578bbe4fdf3bd5c010a58c5f0
- started_at: 2026-11-14T17:07:20.351886+08:00
- completed_at: 2026-11-14T17:41:22.576677+08:00

## Summary

Run new default full-model O physical three-box after measured support repair.

## Requirement

Frozen generation4 plan; actual floor/floor/stack, qualified Atlas and source
continuity, no forbidden physical contacts, complete capture and teardown.

## Changed

Evidence only; no source/policy edits during job.

## Verification

`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_o_regression/review_job.py docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_27 --suffix 27`: exit 0, acceptance pass.

`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_o_regression/review_departure.py docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_27 --output docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_27/departure_audit27.json`: exit 0, pass; 103 scenes, three certificates.

## Result

Pass at `7106e0d13a741af578bbe4fdf3bd5c010a58c5f0` for the finite observed O floor/floor/stack functional/contact witness. All three COMPLETE; no forbidden recorded contacts; capture/source/teardown gates pass. Box 1 sampled enclosure separately FAIL (6.706 mm), retained open. No sensor-error, reliability or speedup claim. G and the parent goal remain incomplete.

## Pointers

- docs/plans/LOADING_S3_O_REGRESSION_G4_20261114.md
- docs/agents/discuss/2026-11-14_1706_loading-s3-o-regression-g4.md
- docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_27/

- docs/status/evidence/loading_tolerance_go/20261114/S3_O_MEASURED_SUPPORT_REGRESSION_REPORT.md
