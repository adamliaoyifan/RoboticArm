# 2026-11-13 -- Native pickup-view motion and continuous derivative certification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-MOTION
- base_revision: 72e94988e4f74f278728e7743313ed4361983450
- started_at: 2026-11-13T17:05:40+08:00
- completed_at: 2026-11-13T17:40:25+08:00

## Summary

Native view-motion preparation committed at aaeaa84d. Actual low-limit control
exposed knot-only native certification; de9a3487 fixes continuous controller
velocity/acceleration bounds without changing paths or policy limits.

## Requirement

Plan-only fixed camera mount, preserved full private O/static inputs and measured
pickup obstacle, native IK/connection/timed certification/source checks. Exact
plan SHA256 72b63ee3a82708e1f3f7233fd62645a920cb64368c1805ec056ddd5a9ea06bc9. Execution/association remain open.

## Changed

view_scene, view_motion, view_certification, rpc; optional no-touch scenes policy;
native validate_route_node/trajectory_derivative_bounds.hpp; CMake; native/math/
RPC tests, installation checks and normative orchestration contract.

## Verification

- python3 docs/status/evidence/loading_tolerance_go/20261113/s2_view_motion_gate.py s2_view_motion_03:87PASS,131 C++/NumPy polynomial cases, source drift[].
- same helper s2_view_motion_native_05 --native:7PASS,64 native CDR exact, exits0.
- same helper s2_view_motion_preparation_02 --native --suite preparation:26PASS,511 boundaries exact, workers terminal/native exits0.
- same helper s2_view_motion_endpoints_02 --native --suite endpoints:7PASS,20 CDR exact, workers terminal/native exits0.
- scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261113/build_15_view_motion_final:PASS, changed_inputs[].
- scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/loading_tolerance_go/20261113/install_check_15_view_motion.json:205PASS.

## Result

Pass at de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f. Original failure preserved. No sim/controller/hardware
qualification; full active-view lifecycle and parent goal remain open.

## Pointers

- docs/agents/discuss/2026-11-13_1705_loading-s2-view-motion.md
- docs/plans/LOADING_TOLERANCE_S2_VIEW_MOTION_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_MOTION_REPORT.md
