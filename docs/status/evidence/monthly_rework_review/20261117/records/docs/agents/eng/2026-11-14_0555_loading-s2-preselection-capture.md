# 2026-11-14 -- Preserve preselection observation failure inputs

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-PRESELECTION-CAPTURE
- base_revision: 539d415a86462ba6569c8c56dc34ddf4d939d2ed
- started_at: 2026-11-14T05:54:41+08:00
- completed_at: 2026-11-14T06:04:04.032091+08:00

## Summary

Enable existing anomaly capture for explicit sim faults,save exact original/output frames before valid pickup selection,and distinguish failure diagnostics from selected pickups. Generic perception and planning decisions unchanged.

## Requirement

Finite source/installed conformance and read-only run16 audit correction per dispatched plan;no live rerun in this unit. Failed or missing exact inputs stay explicit.

## Changed

- Diagnostic event reader and shared bounded fixture payload ownership;actual runner sensor capture topics and environment;selected-domain audit;focused behavioral tests and closest README.

## Verification

- Source03 and installed02 finite gates184pass each,0fail/skip;actual installed script/module origins and bytes verified.
- Build45all12packages/source stable;check_install238pass;retained245121743bytes<384MiB.
- Read-only run16 audit NOT_EVALUATED/0selected;run15 still INCOMPLETE/1missing selected window. Original manifests unchanged.
- git diff --check passes;global document checker192existing issues,no new task issues.

## Result

- pass at `d795292f67bc91e006968db906a07efe0373948b`;diagnostic conformance only. Root cause and actual triggered recovery still open.

## Pointers

- `docs/plans/LOADING_S2_PRESELECTION_CAPTURE_20261114.md`
- `docs/agents/discuss/2026-11-14_0553_loading-s2-preselection-capture.md`
- `docs/status/evidence/loading_tolerance_go/20261114/O_TRIGGERED_VIEW_16_REPORT.md`

- `docs/status/evidence/loading_tolerance_go/20261114/PRESELECTION_CAPTURE_REPORT.md`
