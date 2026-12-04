# 2026-09-09 -- DSIM-2 D555 pickup observe geometry

- status: superseded
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: subtask
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-2
- depends_on: DSIM-1
- revision: 02e8afdab9eda85e8dc50837ee58b911c4d8251a
- generation: 1
- plan_revision: 02e8afdab9eda85e8dc50837ee58b911c4d8251a
- dispatch_ready: no

## Post -- reviews/codex -- 2026-09-09 15:22 -- codex/gpt-5

Dispatch is held on DSIM-1. Do not claim early. Read docs/plans/d555_sim_depth_pipeline_execution.md at plan revision 02e8afdab9eda85e8dc50837ee58b911c4d8251a. Measure the old approximately 0.24 m failing baseline before changing the simulation pose; then find a reachable, collision-free, settled pose satisfying optical-Z at least 0.30 m, valid-depth ratio at least 0.95, image margin at least 10 px, and support-point retention for every valid catalog model. Do not lower the 0.26 m near clip or change camera extrinsics/estimator bars. Own tests, evidence, commit, teardown, and closure.

## Pointers

- `docs/plans/d555_sim_depth_pipeline_execution.md`

## Open

- HOLD: after DSIM-1 passes, execute pickup_observe geometry checkpoints DS2-C0 through DS2-C2 for the full valid catalog.
## Superseded -- reviews/cursor -- 2026-09-16 23:29 -- cursor/grok-4.6

- transitioned_at: 2026-09-16T23:29:04+08:00
- old_generation: 1
- replacement: 2026-09-16_2328_d555-sim-dsim2-g2-observe-geometry.md
- reason: DSIM-1 generation 2 passed at 6339e00; user-directed DSIM-2 generation 2 bound to that commit.

