# 2026-11-27 — IK recompilation hypothesis audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Production IK uses a precompiled persistent KDL/C++ service; no per-request compiler path found. Each request rebuilds its collision scene. Independently decoded and SHA-verified 14,459 G7 aperture/atlas IK responses: scene assembly totals 313.76 seconds, 40.7% of 770.28 seconds native service time. Nineteen request responses are absent and excluded. Four relevant source files match the archived frozen tree. No product changes or new native/live calls. Recommend measuring bounded full-scene reuse with independent query state; do not cache timeout as unreachable or equate repeated scene identity with repeated target feasibility.

## Pointers

- `docs/status/evidence/ik_runtime_cost/20261127/REPORT.md`
- `docs/status/evidence/ik_runtime_cost/20261127/audit.py`
- `docs/status/evidence/ik_runtime_cost/20261127/summary.json`
- `src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp`
