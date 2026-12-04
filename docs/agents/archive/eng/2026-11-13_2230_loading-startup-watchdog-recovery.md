# 2026-11-13 -- Bounded startup probe and operation admission

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: STARTUP-WATCHDOG-RECOVERY
- base_revision: d6e2a276e6268a295bd033a9ab80af039518ac53
- started_at: 2026-11-13T22:12:20+08:00
- completed_at: 2026-11-13T22:32:27+08:00

## Summary

Reproduced single pending RPC timeout despite actual independent replies, repaired bounded read-only recovery and gated scored operations on verified owned startup receipt.

## Requirement

Preserve deadlines and independent readiness; native behavioral evidence before edits; no motion/perception tuning.

## Changed

wait_controller_manager.py, startup_admission.py, simulation.py, closest architecture/install contract and focused tests. Commits dae05b31 and66022087.

## Verification

- `python3 docs/status/evidence/loading_tolerance_go/20261113/startup_watchdog_gate.py baseline01 --baseline`: reference behavior reproduced.
- `python3 docs/status/evidence/loading_tolerance_go/20261113/startup_watchdog_gate.py native02`:54pass4skip; capture/source checks pass.
- `scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261113/build_25_startup_watchdog`:12packages pass,zero drift.
- `scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output docs/status/evidence/loading_tolerance_go/20261113/install_check_25_startup_watchdog.json`:219checks pass.

## Result

Pass at 660220879c90689f46ceab80729799a1ef14c034. Finite mechanism coverage only; cargo regression and recovery witness remain open. native01 raw-capture limitation preserved in report.

## Pointers

- docs/plans/LOADING_STARTUP_WATCHDOG_RECOVERY_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/STARTUP_WATCHDOG_RECOVERY_REPORT.md
- docs/agents/discuss/2026-11-13_2211_loading-startup-watchdog-recovery.md
