# 2026-11-20 -- G5 terminal evidence repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Fixed demonstrated terminal-capture omission for single-box observation qualification failures. All terminal exceptions with a collector now receive the existing hold; recoverable cycle refusals remain separate. Product 9d82b228. Final installed behavioral suite 106 pass, production build 15 packages pass, install 283/283. No live run or geometry/map-policy change. Observation root cause and complete sensor-window readiness remain open; dispatch offline diagnosis before another product campaign.

## Pointers

- docs/plans/G5_CAPTURE_REPAIR_AND_DIAGNOSIS_20261120.md
- docs/status/evidence/g5_capture_repair/20261120/REPORT.md
- docs/status/evidence/g5_capture_repair/20261120/diagnostic_inputs.sha256
- docs/agents/discuss/2026-11-20_1542_g5-terminal-capture-repair.md
