# 2026-11-02 -- Dual backend integration requirement

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requires waiting for both self-developed OCC and OctoMap deliveries to finish, confirming the exact code to integrate for each, then integrating both into master. All their consumers must support either backend's output. Both receive depth point clouds. Subsequent real-hardware performance comparison is intended. This records requirements, not a dispatch-ready acceptance plan or authorization to run hardware now.

## Requirement

- Keep current implementation/acceptance lineages intact. Task status done alone does not prove product acceptance; review each final report, failures, and unevaluated scope before integration.
- Freeze both source revisions and dependencies after completion. Build one isolated master-based integration candidate, compact new commits by coherent units, preserve original refs and evidence mapping, and validate the resulting candidate before master integration. Do not rewrite existing shared master as a prerequisite.
- Use a common depth-cloud input contract: units, frame, acquisition timestamp/clock, sensor ray origin, timestamp-matched transform, filtering, crop geometry and resolution. XYZ endpoints alone do not specify free-space ray observations.
- Inventory every production consumer and each required query/output. Normalize backend outputs through explicit adapters: unknown/free/occupied, surface/support/free-space semantics, geometry, snapshot identity/freshness, errors, pagination and lifecycle where applicable. Backend numerical outputs need not be bit-identical.
- Consumers must operate through the shared contract with either selected backend. Required capabilities absent from a backend must be implemented or explicitly resolved before claiming compatibility; unsupported responses alone do not establish functional compatibility. Do not silently use ground truth, fabricate free space, or switch backends on failure.
- Prefer startup/configuration backend selection for this scope; live state migration/hot switching is not requested.
- Run the same consumer behavior cases for both backends, including empty/unknown, occupied, stale, reset and error cases. The later executable plan must pin the consumer inventory, commands, sample counts, thresholds, artifacts and dirty-state policy before dispatch.

## Real-hardware comparison intent

First capture a single real depth stream with TF, sensor origins, timestamps and configuration for deterministic paired replay. Compare both backends serially on the same hardware, matched input histories and common resolution; distinguish full-ray comparable-work mode from each deployment configuration. Then evaluate live ingest and actual consumer response. Record input-to-readable-output latency, full consumer-query latency, throughput, backlog/drops, CPU, memory, map quality and freshness; separate cold start and steady state. Use balanced AB/BA repetitions and retain failures. Exact hardware/workload/repetitions and acceptance thresholds remain to be frozen; no hardware benchmark or motion is dispatched here.

## Existing scope gap

OCC_END_TO_END_BACKEND_EVALUATION_20261030.md section 2.3 explicitly excluded OctoMap from ComputePlacement and permitted unsupported capabilities. That historical comparison does not establish this new all-consumer dual-backend requirement. Preserve its history; a future integration contract must explicitly supersede that limitation for the required consumer set. Newer freespace delivery work may provide part of the implementation, but compatibility must be demonstrated on the integrated revisions.

## Pointers

- docs/agents/reviews/2026-11-02_1610_occ-master-history-audit.md
- docs/plans/OCC_END_TO_END_BACKEND_EVALUATION_20261030.md
- docs/plans/OCC_SURFACE_FREESPACE_FINAL_DELIVERY_20261101.md
- docs/agents/discuss/2026-11-02_1113_occ-freespace-implementation-g2.md
