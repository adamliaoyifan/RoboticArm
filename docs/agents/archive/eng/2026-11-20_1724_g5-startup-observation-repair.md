# 2026-11-20 -- Startup ULD observation and measured capture windows

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Implemented G5-STARTUP generation 2. Offline FK disproved the proposed legacy portal default before any live run. Observed-only now derives a single optical intent from the active aperture and actual intrinsics, obtains collision-aware IK, then uses MoveGroup with a whole-ULD unknown-space guard. Recorded prehistory and simulated-time posthistory are bounded independently of wall time; reference applicability remains fail-closed on any execution evidence. Final installed 212 tests and 285 install checks pass; build02 15 packages passes. Zero live runs; physical/coverage feasibility remains not_evaluated. Frozen g6 coverage1 then original3 is dispatched to Claude as Q-20261120-3, bound to plan commit 7a0b1385.

## Pointers

- docs/plans/G5_STARTUP_OBSERVATION_REPAIR_20261120_G2.md
- docs/status/evidence/g5_startup_observation_repair/20261120/REPORT.md
- docs/status/evidence/g5_startup_observation_repair/20261120/evaluator_contract.json
- docs/status/evidence/g5_startup_observation_repair/20261120/freeze/identity.json
- docs/agents/discuss/2026-11-20_1707_g5-startup-observation-repair-g2.md
- docs/agents/discuss/2026-11-20_1733_g5-startup-observation-claude-g6.md
