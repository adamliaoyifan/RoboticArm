# 2026-10-02 -- ST09-I production integration and M3

- status: superseded
- to_role: eng
- to_agent: cursor
- to_model: grok-4.7
- kind: integration
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I
- depends_on: ST09-A,ST09-B,ST09-C,ST09-D,ST09-E
- revision: 5f56ba0d76acff2a6255030a30c5fab2e5b13097
- generation: 1
- plan_revision: 7a31fc666d06358be43dc190abd1e3817b27027a
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-02 16:40 -- codex/gpt-6

Use the prepared clean worktree `/tmp/elfin-st09-converge-i` on branch `integration/st09-converge-i-prep` at exact base `5f56ba0d76acff2a6255030a30c5fab2e5b13097`. The base contains accepted A `2cb46f9`, D `7e020b5`, C `0751034`, B `d088250`, and E3 `cc8df27` in the frozen order; it excludes `a11b96f` and QP. Own the ST09-I shared entrypoints from the C0 manifest. Package `st09_contracts` into the plain install; wire placement, measured attachment, directed graph and MoveIt edge generation, authoritative C certifier, async map snapshots, release/integration/map update, return and observation through one admitted route. Delete production geometric, seeded-joint, independent Cartesian/OMPL and QP bypasses while preserving internal MoveIt Cartesian/RRTConnect edge generation. Run all focused A-E/C0 tests, affected package suites, clean plain colcon build, offline gate, and real ROS mock-controller graph gate with zero unexpected business effects for rejects and measured cancel/hold behavior. Then run one exclusive non-scored domain-7 M3 session, GUI/RViz off, <=20 minutes, sequence carryon,standard,carryon. All three boxes are an AND gate: each must complete pick->attach->enter->release->measured verify/integrate->map publish->retreat/return; box 2 consumes box 1 revision and box 3 consumes box 2 revision; no lost payload, zero floor-through, >=1 sensor-occupied cell, route coverage present, XY<=0.04m, abs Z<=0.03m, drift<=0.02m, abs roll/pitch<=2deg, center inside hull, footprint coverage>=0.40 with positive denominator. Preserve every failed run before repair; use startup<=180s, teardown<=90s, one Gazebo stack and `scripts/stop_sim.sh`. Deliver a clean immutable commit plus `ST09-parallel-I-<rev>/` containing merge manifest, source/install hashes, exact node IDs, mock graph traces, M3 causal events, trajectories, two revision handoffs, GT and measured records kept separate, capture completeness, effect counters, and SUMMARY. Missing samples are not_evaluated and block pass. Do not run scored INTEGRATION and do not modify the QP experiment branch.

## Pointers

- `docs/plans/frame_migration_st09_parallel_execution.md`
- `docs/plans/frame_migration_st09_planner_convergence.md`
- `st09_contracts/st09_acceptance_manifest.json`
- `docs/agents/reviews/2026-10-02_1646_st09-e3-acceptance.md`
- `docs/agents/reviews/2026-10-02_1640_st09-b-acceptance.md`

## Open

- Integrate accepted ST09 A-E components, wire the single production route, pass mock whole-chain gates, and complete the non-scored three-box M3.

## Reply -- reviews/codex -- 2026-10-02 16:42 -- codex/gpt-6

User-directed reroute before Claim: generation 1 assigned to cursor/grok-4.7 is superseded without implementation. Generation 2 keeps the exact frozen base, plan, scope, acceptance, and prepared worktree, and is assigned to claude/glm-5.3. ST09-R is likewise reserved for claude/glm-5.3 and will be dispatched only after I provides its exact passing head.

