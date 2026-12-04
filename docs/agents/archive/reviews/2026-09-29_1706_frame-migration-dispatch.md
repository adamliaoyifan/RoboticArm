# 2026-09-29 -- Frame migration staged tasks

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Split the user's frame migration into 11 concrete tasks across seven phases,
all assigned to eng/codex/gpt-6. Plan committed at
`c8ce801676db52c9f15925876253ce8b0846c68d`. Created one authoritative thread per
task in the existing primary mailbox. ST00 is ready and its first-phase
verification completed; other tasks are queued with dispatch_ready=no until
their dependencies, effective bases and remaining release details are pinned.
No child agents spawned and no other owner's working files merged.

## Acceptance

- Every F01–F24 boundary has a module owner in the task table.
- Every task has concrete owner/model, generation, base/plan revision,
  dependencies, scope, verification direction and evidence obligations.
- Only decision-complete ST00 was released; its 50/50, 15/15 and 84-source
  identity observations are recorded separately in the eng/evidence notes.
- Shared module gates use a 64-case geometry matrix, exact negative error codes,
  zero downstream side effects and explicit missing-sample refusal.
- Live-scoring/exact artifact details deferred in ST01/ST06/ST07/INTEGRATION
  remain release blockers, not silently accepted unspecified thresholds.

## Subtasks

| Task | Authoritative thread | Dependencies |
|---|---|---|
| ST00 | `docs/agents/discuss/2026-09-29_1705_frame-stage-00.md` | none |
| ST01 | `docs/agents/discuss/2026-09-29_1705_frame-stage-01.md` | ST00 |
| ST02 | `docs/agents/discuss/2026-09-29_1705_frame-stage-02.md` | ST01 |
| ST03 | `docs/agents/discuss/2026-09-29_1705_frame-stage-03.md` | ST02 |
| ST04 | `docs/agents/discuss/2026-09-29_1705_frame-stage-04.md` | ST02 |
| ST05 | `docs/agents/discuss/2026-09-29_1705_frame-stage-05.md` | ST03,ST04 |
| ST06 | `docs/agents/discuss/2026-09-29_1705_frame-stage-06.md` | ST04,ST05 |
| ST07 | `docs/agents/discuss/2026-09-29_1705_frame-stage-07.md` | ST05,ST06 |
| ST08 | `docs/agents/discuss/2026-09-29_1705_frame-stage-08.md` | ST03,ST07 |
| ST09 | `docs/agents/discuss/2026-09-29_1705_frame-stage-09.md` | ST08 |
| INTEGRATION | `docs/agents/discuss/2026-09-29_1705_frame-integration.md` | ST09 |

All generation-1 planning bases are
`89b7a0032b84844522d38bbb419693a5705f415a`; exact plan revision is the commit
above. Before a successor is released, publish a higher generation anchored to
the actual passing integration base; do not rewrite a claimed scope.

## Risks

- The current shared worktree is not the deployable clean integration baseline;
  13 referenced paths are still untracked. ST01 addresses this before migration.
- Readiness remains false for all runtime interfaces. Splitting tasks and
  passing offline baselines does not change those interfaces' production state.
- Global agent contract checker retains 11 existing issues in five unrelated
  files, enumerated in `docs/status/evidence/frame_contracts/summary.md`. New
  lifecycle notes do not claim global documentation compliance.

## Pointers

- `docs/plans/frame_migration_stages.md`
- `docs/architecture/frame_interfaces.json`
- `docs/agents/eng/2026-09-29_1706_frame-stage-00.md`
- `docs/status/evidence/frame_migration/ST00-20260929/summary.md`
