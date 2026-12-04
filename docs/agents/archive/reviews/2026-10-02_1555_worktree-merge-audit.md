# 2026-10-02 -- Worktree merge audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Audited every registered worktree and its branch against `master`, current
task lifecycle records, cleanliness, and commit ancestry. No branch is ready
for direct merge to the dirty primary workspace. ST09-C generation 2 at
`075103478f442383457d4335766c881a87e82355` is accepted as a component input
to the future ST09 integration head; it must remain paired with the pending
ST09-E generation-2 repair because its ancestry retains the incomplete first
E implementation. ST09-B and ST09-A are active, QP remains experiment-only,
and the older migration stages are already ancestors of the C0/C2 lineage.

Outside ST09, four branches retain distinct product value: the site hardware
runtime at `50a7b5000688b4617af37c3fda1f6c7207425fd1`, post-place confirmation
at `11812d24bbebd8dc03d69024bd7a3c723c8cf2d7`, the ROS-free exploration
policy at `3dca6f9e12df44a1046d50609b789f5fe598fb06`, and the deferred dynamic
suction dry-run fix at `5b414cb2cbcffa16a14850165d24da98819c400b`.
They are preservation or forward-port candidates rather than direct merges:
the first three are substantially stale or overlap current planning/runtime
work, while the fourth was explicitly deferred by the user to dynamic-suction
integration.

ST09-A subsequently passed at
`2cb46f93b3d3269fe50203317667a3b1438b6c62` and ST09-D passed at
`7e020b5d5dd6b27ec2563189bc5fa5f661635cf3`. Both are clean independent
descendants of C0. Their changed-file sets do not overlap each other or the
accepted C/E component head, so they are eligible inputs to ST09-I after the
remaining B and E tasks close. D's saved-view replay intentionally lacks the
capture-time camera-to-container TF; live TF joining remains an integration
and release obligation.

## Pointers

- `docs/agents/discuss/2026-10-02_1531_st09-c-certifier-g2.md`
- `docs/agents/discuss/2026-10-02_1542_st09-e-evidence-g2.md`
- `docs/agents/discuss/2026-10-02_1457_st09-b-route-claude-g2.md`
- `docs/agents/discuss/2026-10-02_1516_st09-a-placement-claude-g2.md`
- `docs/agents/discuss/2026-10-02_1517_st09-d-map-attachment-claude-g2.md`
- `docs/plans/frame_migration_st09_parallel_execution.md`
- `docs/agents/discuss/2026-09-14_0917_sim-r1-2-glm53-parallel-planning.md`
- `docs/agents/discuss/2026-09-29_1453_post-place-st4-sim.md`
