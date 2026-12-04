# 2026-11-29 -- Portal search efficiency diagnosis

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only response to user question about manually prescribed routing and intermediate waypoints. Recomputed retained 10ms connection diagnostics: 74 calls, 173.143s native total; direct interpolation costs 0.945s and solves 35 calls; failed-call planning pipelines consume 126.914s. All 24 failed calls are DEADLINE, not proofs of infeasibility. Frozen code already uses outside/plane/inside aperture targets with multiple headings/points/seeds and four sequential edges. Proposed lazy multi-branch portal graph, guidance, and profiling are hypotheses requiring matched offline validation, not implemented gains. Caller/native IK timing gap remains unprofiled. No source change or live run; original capacity work stays paused.

## Pointers

- `docs/status/evidence/physics_step_performance/20261129/optimization_diagnosis01.json`
- `docs/status/evidence/physics_step_performance/20261129/connection_deep_dive01.json`
- `docs/status/evidence/physics_step_performance/20261129/CONNECTION_DETAILS.md`
- `build/agent-worktrees/joint-packing-search-g2-20261129/src/luggage_planning/luggage_planning/joint_operation/aperture.py`
