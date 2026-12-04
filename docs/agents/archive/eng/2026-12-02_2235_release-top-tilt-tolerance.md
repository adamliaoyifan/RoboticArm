# 2026-12-02 -- User-approved release top tilt tolerance

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User supersedes strict upright check: tilt below 0.1 rad admitted; boundary and above refused (1e-12 numerical equality band). Actual tilted top plane used for per-column coverage, with pose/map unchanged. Commit 997087a1. Build and 37 installed controls plus 368 installation checks pass. Recorded failure pose admitted in synthetic one-column control; no new live run, original live failure preserved.

## Pointers

- docs/agents/discuss/2026-12-02_2050_cargo-state-ownership.md
- build/agent-worktrees/canonical-phase-geometry-20261202/docs/status/CARGO_STATE_OWNERSHIP_20261202.md
- docs/status/evidence/cargo_state_ownership/20261202/upright01/summary.json
