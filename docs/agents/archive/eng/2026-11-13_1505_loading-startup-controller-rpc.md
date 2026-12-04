# 2026-11-13 -- Controller-manager readiness response

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: STARTUP-RPC
- base_revision: eec3d3e91d8db1fb7e1e84f0d77322adb998e50a
- started_at: 2026-11-13T14:57:54+08:00
- completed_at: 2026-11-13T15:09:13+08:00

## Summary

Actual typed read-only response replaces graph-name startup readiness. Lost
vendor-plugin response is not claimed fixed. Current full-model regression pending.

## Requirement

Plan SHA d6cbfa247cccf9efefe5807f1ef8ebb29e4dfeffc22a5c21a8ceac34a942cd5b;
keep startup evidence and separate responding manager from active controllers.

## Changed

- de33db5e: watchdog typed response and bounded deadline/context/capture, actual
  ROS tests, runner evidence wiring, historical log-label reader, simulation docs.
- 372fc11d: installed watchdog source-byte parity check.

## Verification

- Exact command archived startup_rpc_preflight_01.json:
  scripts/production/run.sh python3 scripts/production/test_source.py -q on
  test_controller_manager_probe_native.py, test_startup_probe.py and
  test_operation_readiness.py;42 passed/3skipped. Real client-only/responding/
  advertised-unresponsive cases distinguish all required outcomes.
- scripts/production/build.sh --evidence .../build_07:PASS (6.881s).
- scripts/production/check_install.py --output .../install_07.json:194PASS.
- Exact no-start simulation runner command in readiness02 manifest:STARTUP_READY,
  capture true, actual manager response stored, teardown0/no residuals.
- Regression05 running separately; not a completed acceptance claim.

## Result

Pass for startup-response gate at372fc11d. Original underlying transport failure
retained as open risk. Broader goal remains active.

## Pointers

- docs/agents/discuss/2026-11-13_1457_loading-startup-controller-rpc.md
- docs/plans/LOADING_STARTUP_CONTROLLER_PROBE_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/STARTUP_RPC_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261113/readiness_02/manifest.json
