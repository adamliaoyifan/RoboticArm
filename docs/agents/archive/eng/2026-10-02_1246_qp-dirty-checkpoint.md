# 2026-10-02 -- QP dirty tree checkpoint

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Saved a restorable checkpoint of the ST09 shared dirty tree at
`2ea75165dd05de4ce042084e300a6b2f725447e3` with zero commits above that base.
Restore of 237 hashed files matched. The tree is not a freeze candidate.
QP diagnostic findings, the fail-closed certifier, and the rehearsal-52 /
replay samples stay reusable. Production place motion converges to MoveIt 2
plus the reachable directed graph. Green `qp_carry` unit tests do not add a
parallel carry planner. ST09 generation 5 stays claimed; a higher generation
does the convergence later.

## Pointers

- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/BOUNDARY.md`
- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/MANIFEST.json`
- `docs/plans/qp_carry_trajectory.md`
- `docs/agents/discuss/2026-10-02_1022_qp-carry-handoff.md`
- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
