# 2026-12-02 -- unified envelope 1 cm implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CANONICAL-GEOMETRY-20261202
- subtask: SPATIAL-1CM
- base_revision: 2175b7680f504ce1bdc6528e256af001fde58215
- started_at: 2026-12-02T17:10:13+08:00
- completed_at: 2026-12-02T17:41:06+08:00

## Summary

Implemented explicit engineering 1 cm observed-free-space bound shared by hardware/simulation. Integrated acceptance blocked by one complete-preparation resource failure; production default unchanged.

## Requirement

Approved plan frozen at fc04e25d in isolated canonical-phase-geometry repository. Preserve carried geometry and ceil erosion; do not label engineering assumption calibration; require 3/3 offline before live single/three gates.

## Changed

- Spatial policy, frozen JSON, settled qualification receipts, shared launch parameters, runtime compatibility and focused behavior controls.
- Implementation 66b09219; legacy Grid G initialization fix 4e227d84; test 753eded3.

## Verification

- Clean build05 at 753eded3; 674 installed behaviors, 367 install checks, 256 envelope identities pass.
- All 4,032 old-free cells blocked; 227 admissions replayed; 18 upper bindings remain blocked.
- Historical observed shrink not proven; retained authority remains.
- Full preparation 2/3 complete certified, total wall 25.044/116.921/420.361 s. Case2 SESSION_RESOURCE_LIMIT at 256 MiB, not timeout. Infrastructure exit0 is not product success; explicit adjudication preserved.
- behavior03 harness path failure preserved; behavior04 absolute paths pass. No live tests or default promotion. No owned process residuals.

## Result

- blocked: offline integration gate requires 3/3; do not launch scored simulation or retry to overwrite failure.

## Pointers

- `build/agent-worktrees/canonical-phase-geometry-20261202/docs/status/UNIFIED_ENVELOPE_1CM_20261202.md`
- `docs/status/evidence/unified_envelope_1cm/20261202/preparations01/adjudication.json`
- `docs/status/evidence/unified_envelope_1cm/20261202/behavior04/console.log`
- `docs/agents/discuss/2026-12-02_1709_unified-envelope-1cm.md`
