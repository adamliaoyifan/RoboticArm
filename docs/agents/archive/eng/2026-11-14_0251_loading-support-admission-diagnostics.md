# 2026-11-14 -- Source-bound selected-placement diagnostics

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-PLACEMENT-ADMISSION-DIAGNOSTICS
- base_revision: 2b32db763c11de7d760867abe41ccc8bbd691c02
- started_at: 2026-11-14T02:43:24+08:00
- completed_at: 2026-11-14T02:52:24+08:00

## Summary

Added bounded same-predicate settled-target diagnostics with actual map/geometry
identity; original run13 decisions unchanged. No support/perception/policy tuning.

## Requirement

Exact diagnostic plan: preserve original callable/bool API decisions, expose
reached support criteria, bind runtime evidence, prove original raw-map replay
parity and installed behavior without a new live run.

## Changed

- `selected_pose_admission.py`: opt-in explain through shared predicate.
- `placement_prior/requests.py`: optional synchronous verdict capture, bool API.
- `joint_operation/runtime_ports.py`: actual-source/geometry-bound evidence.
- Two focused test modules, installed checks and closest architecture contract.

## Verification

- Source targeted pytest49pass0skip, installed49pass0skip with import receipts.
- Source and installed replay:34 leases/6versions/12 same decisions, original
  predicate independently agrees; original raw hashes validate.
- Production build36 all12 pass; check_install231pass;2088source hashes stable;
  git diff --check pass. Exact commands/results in report/plan.

## Result

Scoped pass at98ad18f5003b4aa52db514588fd85a58bc0b04e7. No complete three-box or
active-view/G-O acceptance claimed; support-rule redesign remains separate.

## Pointers

- docs/agents/discuss/2026-11-14_0243_loading-support-admission-diagnostics.md
- docs/plans/LOADING_SUPPORT_ADMISSION_DIAGNOSTICS_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/SUPPORT_ADMISSION_DIAGNOSTICS_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/support_diagnostics/after.json
