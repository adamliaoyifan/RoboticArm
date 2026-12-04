# 2026-11-14 — Mixed O initial rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S5-O-MIXED-REHEARSAL
- base_revision: b88ea606661d875431396a69c38ba46b7583f300
- started_at: 2026-11-14T22:40:16+08:00
- completed_at: 2026-11-14T22:47:36.553584+08:00

## Summary

Startupready,LiDARpositive41cameraempty20. Exact21cloudTFprovesnohulloverlap.

## Requirement

Generation1positivebothatstartupnotmet;notpartialpass. No motionauthorized.

## Changed

Evidenceonly. No codechange.

## Verification

Production simulation.py withoutstart,explicitrgbd_lidar:STARTUP_READY/clean.
Read-onlymixedauditexit1bothpositivegate;exactTF/pointcoverageauditexit0,
21cloudsallnohulloverlap. Commandsandcounts inREPORT.md.

## Result

Generation2readinessPASSatb88ea606661d875431396a69c38ba46b7583f300; geometric
qualificationcriterionneedshighergeneration.No newworld justtochangeoutcome.

## Pointers

- docs/plans/LOADING_O_MIXED_REHEARSAL_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/o_mixed_startup_01/REPORT.md

Generation1positivebothcriterionnotmet,preserved. G2newplanqualifiesexpected
zerooverlapcamerausingexactrecordedTF/21cloudsand41positiveLivoxreceipts.
production/run.sh /usr/bin/python3 .../o_mixed_startup_01/qualify_generation2.py
exit0/12gatespass,no newworld.Nofullmixedoperationclaim.
