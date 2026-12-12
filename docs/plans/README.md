# Plans

Active plans only. Completed plans are indexed in
[`docs/archive/plans/README.md`](../archive/plans/README.md). Do not dispatch
an archived plan.

## Active

| Plan | Why it remains |
|---|---|
| [Preloaded packing and Newton policy evaluation](../../research/packing_newton/PLAN.md) | Proposed NP-v1 with per-PR verification, dispatch_ready=no |
| [规则与学习策略切换和闭环回放](../../research/packing_newton/POLICY_PLAN.md) | PE-v1，新 master 分阶段验收 |
| [CALL_ROUTE_CONSOLIDATION_20261116.md](CALL_ROUTE_CONSOLIDATION_20261116.md) | Current development line |
| [CALL_ROUTE_SCHEMA_DIFF_20261116.md](CALL_ROUTE_SCHEMA_DIFF_20261116.md) | Schema diff for that line |
| [2026-11-26_development-line-integration.md](2026-11-26_development-line-integration.md) | Integration record for this branch |
| [2026-11-26_compact-capacity-exploration.md](2026-11-26_compact-capacity-exploration.md) | Capacity goal is not closed |
| [2026-11-26_compact-placement.md](2026-11-26_compact-placement.md) | Same capacity lineage |
| [2026-11-27_compact-boundary-stability.md](2026-11-27_compact-boundary-stability.md) | Fixed-boundary continuation; still listed for a keep-or-drop decision |
| [JOINT_PACKING_SEARCH_20261128.md](JOINT_PACKING_SEARCH_20261128.md) | M6/M7 still open |
| [ULD_UPPER_LAYER_V1.md](ULD_UPPER_LAYER_V1.md) | Upper-layer threads still open |
| [ULD_CUROBO_CPU_BENCHMARK_G1.md](ULD_CUROBO_CPU_BENCHMARK_G1.md) | cuRobo backend thread still open |
| [placement-budget-improvement-20261203.md](placement-budget-improvement-20261203.md) | Proposed 2026-12-03, not dispatched; do not start it from a leaf |
| [WORKTREE_OPTIMIZATION_CONSTRAINT_20261207.md](WORKTREE_OPTIMIZATION_CONSTRAINT_20261207.md) | Active constraint: one baseline, no new optimization worktree |
| [STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md](STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md) | Active Stage 3 LiDAR C++ frontend, unified dual-launch, and pure-LiDAR verification plan |

Normative contracts for the production route:
[production_orchestration.md](../architecture/production_orchestration.md),
[placement.md](../architecture/placement.md),
[cargo_grid.md](../architecture/cargo_grid.md).

## Research

- [learned_placement_research/README.md](learned_placement_research/README.md) — research discussion; not a production dispatch

## Archive

Completed OCC, frame migration, loading, production-route, packing-search,
G4–G12, and retired experiment plans:
[`docs/archive/plans/`](../archive/plans/README.md).
