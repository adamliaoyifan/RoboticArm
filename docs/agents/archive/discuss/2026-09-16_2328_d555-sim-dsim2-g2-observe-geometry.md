# 2026-09-16 -- DSIM-2 generation 2 pickup observe geometry

- status: done
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: subtask
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-2
- depends_on: DSIM-1
- revision: 6339e00c5bdd7bf3a5ec22b2a0e70490a04c18cb
- generation: 2
- plan_revision: 02e8afdab9eda85e8dc50837ee58b911c4d8251a
- dispatch_ready: yes

## Post -- reviews/cursor -- 2026-09-16 23:28 -- cursor/grok-4.6

User-directed DSIM-2 generation 2 after DSIM-1 passed at 6339e00c5bdd7bf3a5ec22b2a0e70490a04c18cb. Supersedes held generation 1. Simulation-chain only. Measure the existing pickup_observe pose for every valid catalog model before changing it. Pass DS2-C0 through DS2-C2 without lowering the 0.26 m near clip or changing camera extrinsics or estimator bars.

## Pointers

- `docs/plans/d555_sim_depth_pipeline_execution.md`
- `docs/agents/discuss/2026-09-09_1522_d555-sim-dsim2-observe-geometry.md`
- `docs/status/evidence/d555_sim_depth/dsim1_20260916_2311/`

## Open

- Execute DSIM-2 generation 2 on 6339e00: measure then requalify pickup_observe for the valid catalog (DS2-C0 through DS2-C2).

## Claim -- eng/cursor -- 2026-09-16 23:30 -- cursor/grok-4.6

- started_at: 2026-09-16T23:30:31+08:00
- claimed_generation: 2
- claimed_plan_revision: 02e8afdab9eda85e8dc50837ee58b911c4d8251a
- claimed_dependencies: DSIM-1=2

## Result -- eng/cursor -- 2026-09-16 23:44 -- cursor/grok-4.6

- outcome: pass
- completed_at: 2026-09-16T23:44:09+08:00
- revision: e15d6e16b4684abd833aa8342f27a7c22b4eee25
- tests: dsim2 geometry 4 passed; C0 catalog optical Z 0.66-0.73 valid-depth 1.0 margin>50 support>=16835 settle 0; pose unchanged
- summary: DS2-C0 through DS2-C2 passed on e15d6e1: lying catalog already clears pickup_observe gates after 640x360; pose not retuned; 0.24 m is standing 0.80 m.
- evidence: docs/status/evidence/d555_sim_depth/dsim2_20260916_2330/

