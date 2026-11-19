# 2026-11-19 -- TIMING-REPORT implementation

- role: eng
- agent: codex-evidence
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: TIMING-REPORT
- base_revision: 2e45cc64befcf5933da7c0fec11ac1d262b8d11f
- started_at: 2026-11-19T12:32:52+08:00
- completed_at: 2026-11-19T12:40:14+08:00

## Summary

Extended the existing timing report with failed-request identity joins, outer
interval accounting, execution duration independent of feedback, trajectory
winding/vertices, explicit settling windows and minimum-sample coverage.

## Requirement

- O5 measurement/reporting at plan revision 7ae8f6a51619b4027149c0b85188592ef1fdf284;
  no planner, motion, simulation or scored-run changes.
- Union plus unassigned time equals wall within 1 microsecond for finite audited
  windows; absent and ambiguous branches explicitly not_evaluated.

## Changed

- `scripts/production/timing_report.py`
- `scripts/production/timing_measurements.py`
- `scripts/production/test_timing_measurements.py`

## Verification

- `scripts/production/run.sh env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q --maxfail=1 --tb=short scripts/production/test_timing_report.py scripts/production/test_timing_measurements.py`: 7 passed, zero failure/error/skip.
- Exact official report commands for three GEN8 archived cases are retained in
  `docs/status/evidence/packing_search_optimization/20261119/O5/manifest.json`.
- Three run, seven preparation and four execution windows all have zero
  accounting residual; 28 motions and 16 settling windows retained.
- Raw CDR CLI control: failed-request identity preserved, 3s unassigned preparation,
  4s planned versus 6s actual motion despite absent feedback, 14rad winding intact.

## Result

- pass at `abb5f9a1b43230db8ae3325adbabe012ebb0cd16` for finite O5 reporting/measurement acceptance.
- Historical isolated geometry, absent retries/execution branches and actual
  timeout branches remain not_evaluated. Combined DEADLINE_OR_CHECK_CAP does not
  establish which limit fired. Hardware parameters require archived configuration
  evidence, not timing inference. No live result is claimed.

## Pointers

- `docs/plans/PACKING_SEARCH_OPTIMIZATION_20261119.md`
- `docs/agents/discuss/2026-11-19_1232_packing-search-timing.md`
- `docs/status/evidence/packing_search_optimization/20261119/O5/README.md`
- `docs/status/evidence/packing_search_optimization/20261119/O5/summary.json`
