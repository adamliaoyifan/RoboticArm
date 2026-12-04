# 2026-12-02 -- Geometry review and optimizer experiments progress

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: in_progress
- parent: GEOMETRY-OPTIMIZER-20261201
- subtask: REVIEW-EXPLORE
- base_revision: 01c2b9eb
- started_at: 2026-12-01T23:25:57+08:00

## Summary

Reviewed geometry/map consistency, candidate coverage/support and phase-specific geometry contracts. Independent trace recomputation confirms upper candidate starvation and stale support-height mechanisms. D4 gate-bypass claim is not established: rejected release observation precedes exploration, final top is accepted, and failed static qualification retains the old bound rather than authorizing shrinkage.

## Requirement

Nine-hour review and expanded-budget offline optimizer exploration, unchanged final validation and no live execution. Preserve every failed generation and distinguish candidate feasibility from net adoption.

## Changed

Isolated branches add bounded generation budgets, feasibility-only research certification, resource-limited unique evidence, optional contact managers/robot hulls, contact Jacobian, solver diagnostics, and explicit research settings. Product optimizer default stays off. Commits ba9974de,0c25022c,2275f411,3d30b2d5,b0bb7cca,11f6269e,54288076. No geometry/map policy changes in this review task.

## Verification

Matrices01,03,04 each complete70cells. FCL matrix02 interrupted at38/70 after concave-wall negative control failure; no promotion. Original7 routes certify. Matrix01 OMPL certifies/adopts all7; exact-mesh TrajOpt certifies3views but total wall erases benefit; no carry optimization certificate. Robot-convex proposal reduces collision query cost and allows2/3view net adoption but carry proposals fail native collision/anchor checks. Contact Jacobian removes repeated collision queries, yet carry remains uncertified: iteration limit, infeasible constraints, and between-collocation collision. Stage04 installed75controls pass. Stage05 development13controls pass; install build and full matrix pending.

## Result

In progress. Larger wall budgets alone do not resolve modeling/discretization limitations. Current evidence does not establish multi-box, placement-quality or live cycle-time improvement.

## Pointers

- docs/status/evidence/geometry_optimizer_budget/20261201/REVIEW.md
- docs/status/evidence/geometry_optimizer_budget/20261201/experiment_contract05.json
- docs/status/evidence/geometry_optimizer_budget/20261201/development_failures05.json
- docs/agents/discuss/2026-12-01_2325_geometry-optimizer-budget.md
