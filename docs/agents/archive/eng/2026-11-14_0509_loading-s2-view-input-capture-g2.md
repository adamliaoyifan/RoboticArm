# 2026-11-14 -- selected raw capture wiring repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-INPUT-CAPTURE
- base_revision: 45ce20f4b42b42a1c90de3a3cd2536f62b3fb337
- started_at: 2026-11-14T05:00:29+08:00
- completed_at: 2026-11-14T05:09:36.513518+08:00

## Summary

Every authorized observed driver cycle records selected raw inputs;actual domain
receipts now expose missing raw directories instead of returning false no-sample.

## Requirement

LOADING_S2_VIEW_INPUT_CAPTURE_G2_20261114.md,measured raw15 missing-window defect.
No perception,planning,motion,map or recovery policy changes.

## Changed

- Driver capture initialization uses explicit start,not three-box mode.
- Optional audit inventories actual selected-domain identity/stamp receipts.
- Real ROS driver constructor/callback and missing-window/duplicate tests,README.

## Verification

94source/94installed pass,0skip/failure;Build40all12/2093source hashes unchanged,
233installed checks. Installed driver actually loaded and byte-equal to source.
Source01 two faulty CDR-comparison assertions retained,only tests corrected.
Read-only old-run audit now reports missing raw window;original Action remains
success. Diff check pass;global document checker192existing issues,all filenames
and fields in evidence;no repository-wide hygiene claim.

## Result

pass at a51115650bd543263e47bc79391234c29f19e5b1,finite diagnostic wiring repair only. Live capture and triggered
recovery qualification remain open;next complete-model run combines both.

## Pointers

- docs/status/evidence/loading_tolerance_go/20261114/VIEW_INPUT_CAPTURE_G2_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/O_RAW_ACQUISITION_15_REPORT.md
- docs/agents/discuss/2026-11-14_0500_loading-s2-view-input-capture-g2.md
