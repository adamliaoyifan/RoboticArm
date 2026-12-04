# 2026-11-14 -- full-model raw acquisition15

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-RAW-ACQUISITION
- base_revision: 45ce20f4b42b42a1c90de3a3cd2536f62b3fb337
- started_at: 2026-11-14T04:48:21+08:00
- completed_at: n/a

## Summary

Real full-model single-box operation COMPLETE and exact consumed data retained;
raw-window acceptance failed because capture was enabled only in three-box mode.

## Requirement

LOADING_S2_VIEW_RAW_ACQUISITION_20261114.md;one actual selected raw window,exact
consumed parity,normal operation and separate physical reference,source unchanged.

## Changed

No product changes during live run. Retained original manifests and independent
reviews;generation2 capture repair follows outside the frozen run.

## Verification

Build39/install233pass;2092source hashes stable. Actual status4/success/COMPLETE,
Oepoch2/revision63/observed611,no payload. All2130serialized driver/prepare/
execution records hash-valid.17loaded enclosure samples maximum excess-13.179mm;
no recorded robot/loaded pairs. Owned terminal/teardown0,residuals[].
Original selected input audit incorrectly returned0/NOT_EVALUATED;corrected audit
exposes missing raw directory. One actual consumed-input control and6offline
faults retained separately,not relabeled independent raw-window parity.

## Result

Open;functional operation success does not pass raw-window acquisition acceptance.
Next complete-model triggered witness will requalify capture after generation2.
Historical envelope issue remains open;no hardware or continuous contact claim.

## Pointers

- docs/status/evidence/loading_tolerance_go/20261114/O_RAW_ACQUISITION_15_REPORT.md
- docs/plans/LOADING_S2_VIEW_INPUT_CAPTURE_G2_20261114.md
