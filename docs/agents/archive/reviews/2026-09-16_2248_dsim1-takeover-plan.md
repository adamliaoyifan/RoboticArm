# 2026-09-16 -- DSIM-1 takeover discussion

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User asked Codex/GPT to take over `Q-20260909-7` / DSIM-1 and discuss the execution path. The old DSIM-1 generation remains held and must not be claimed directly; the safe takeover path is to supersede it with a higher generation bound to a clean descendant after the user-directed PF-R7 stop.

## Acceptance

- Do not claim DSIM-1 generation 1 while `dispatch_ready: no`.
- Treat PF-R10 generation 6 as passed and PF-R7 generation 10 as cancelled/non-certifying by user direction, not as a passing release audit.
- If execution proceeds, issue DSIM-1 generation 2 with exact base revision, exact plan revision, concrete `codex/gpt-5` owner, and `dispatch_ready: yes`.
- Preserve DS1-C0 through DS1-C5 from `docs/plans/d555_sim_depth_pipeline_execution.md`; do not weaken runtime graph, CameraInfo, timing, or adapter evidence gates.
- Keep the DSIM changes simulation-only. Do not alter hardware launch, hardware calibration, deployed TF, or physical D555 behavior under this task.
- Launch owns the simulation dependency graph. Gazebo, bridge, adapter, static transforms, and required simulation publishers must be started by the launch configuration, not lazily started or fetched from scattered runtime code paths. Multiple independent call sites starting the same dependency are a defect because they can create intermittent crashes that are hard to localize.

## Risks

- DSIM-1 changes simulation camera timing and geometry, so they must not be represented as retroactive PF-R10/PF-R7 certification.
- The existing `OPEN.md` row still describes "after PF-R9 g2"; that row is stale as a queue projection, while the DSIM-1 thread itself remains authoritative.
- If DSIM work starts from an unclean or stale base, it can overwrite PF-R10/PF-R7 evaluator repairs or make later integration evidence uninterpretable.
- If simulation dependencies are started from helper code instead of the launch graph, repeated callers can race or double-start components and turn a deterministic wiring error into an intermittent crash.

## Pointers

- `docs/agents/discuss/2026-09-09_1522_d555-sim-dsim1-backend-profile.md`
- `docs/agents/discuss/2026-09-16_0930_pf-r7-generation10-acceptance-redefinition.md`
- `docs/agents/test/2026-09-16_1313_pfr7-g10-availability-blocked.md`
- `docs/plans/d555_sim_depth_pipeline_execution.md`
