# 2026-11-14 -- Simulation pickup workspace wiring

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-SIM-WORKSPACE-WIRING
- base_revision: d795292f67bc91e006968db906a07efe0373948b
- started_at: 2026-11-14T06:18:54+08:00
- completed_at: 2026-11-14T06:22:53+08:00

## Summary

Reproduced stale simulation workspace rejection;bind actual segmenter Node to
selected static scene platform,without generic perception or planning changes.

## Requirement

Same-source geometry,unchanged thresholds,actual ROS Node/predicate behavioural
source/installed tests,diagnostic-only tracked inputs/stats,stable build/install.

## Changed

Focused simulation_pickup_workspace module,sim_world Node factory call,enabled
fixture-only bag topics/install check,and closest README/focused regression.

## Verification

Exact commands:workspace_wiring/gate.py source source01(representation test failure
preserved),source source02(68pass),installed installed01(68pass),all via
scripts/production/run.sh /usr/bin/python3. Build46pass(12packages),239install
checks. Actual Node values plus stored TF/bbox predicate exercised;no live sim.

## Result

pass at 31b9e37baae0853970ffe5e5c75bf5cdabff66d3. Actual triggered recovery remains not_evaluated.

## Pointers

- docs/plans/LOADING_S2_SIM_WORKSPACE_WIRING_20261114.md
- docs/agents/discuss/2026-11-14_0618_loading-s2-sim-workspace-wiring.md
- docs/status/evidence/loading_tolerance_go/20261114/SIM_WORKSPACE_WIRING_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/O_TRIGGERED_VIEW_17_REPORT.md
