# 2026-11-14 -- exact selected input diagnostic capture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-INPUT-CAPTURE
- base_revision: a07631484813ed2ee401b745025eadcebfa5f231
- started_at: 2026-11-14T04:38:54+08:00
- completed_at: 2026-11-14T04:46:00.040871+08:00

## Summary

Optional simulation capture records actual consumed depth/TF/top and audits selected
identity/generation/stamp/depth,without perception/planning/motion changes.

## Requirement

LOADING_S2_VIEW_INPUT_CAPTURE_20261114.md; fix measured raw replay instrumentation
before another fault characterization. Do not infer sensor error or relax gates.

## Changed

- scripts/production/suction_input_evidence.py
- scripts/production/simulation.py explicit diagnostic option/finally audit
- focused behavioral tests and nearest production README

## Verification

47source and47installed checks passed,0skip/failure;actual installed origins and
10scoped source files stable. CLI help/diff check pass. Global document checker
fails192pre-existing issues; every file/field listed in evidence,none in new notes.
Finite runner teardown uses explicit process/ROS stubs,no live Gazebo qualification.

## Result

pass at 45ce20f4b42b42a1c90de3a3cd2536f62b3fb337,only optional diagnostic capture unit. Raw replay matrix,live
triggered recovery,G/O and packing policy alignment remain open.

## Pointers

- docs/status/evidence/loading_tolerance_go/20261114/VIEW_INPUT_CAPTURE_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/VIEW_RAW_CASE_REPORT.md
- docs/agents/discuss/2026-11-14_0438_loading-s2-view-input-capture.md
