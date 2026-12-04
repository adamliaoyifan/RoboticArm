# 2026-11-11 -- Upper-layer V1 G4 decisions

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- completed_at: 2026-11-11T18:20:00+08:00

## Summary

Appended authoritative design generation G4 to the research worktree's single
V1 plan, superseding conflicting earlier scope without changing completed scene
acceptance. First action scope is aligned boxes, geometric-center COM assumption,
60% contact support and configurable 20 mm COM margin. Release follows support
contact; no settling/tilt/slip assumed, with observed violations reported.
No current/torque dependency or regrasp. Real rendered RGB-D through measured-map
planning and real controller/physics execution are required for action acceptance;
GT fixtures are diagnostic/scoring only. Suction panel push surface and contact
patch must be derived from actual tool geometry, not hardcoded paths or targets.
Configuration crossing-boundary behavioral checks and plan invalidation contracts
are specified. No implementation, simulator, new plan, or satellite evidence.
No additional product choice is blocking documentation; unmeasured engineering
thresholds still require measurement and a runnable acceptance contract before
implementation/evaluation dispatch. Design remains dispatch_ready=no.

## Pointers

- /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md
- docs/agents/reviews/2026-11-11_1805_upper-layer-trajectory-options.md
- docs/architecture/privilege_boundary.md
