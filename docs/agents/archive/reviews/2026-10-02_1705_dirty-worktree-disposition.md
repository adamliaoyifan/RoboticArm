# 2026-10-02 -- Dirty worktree disposition audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only audit found six dirty worktrees. The primary workspace must be
preserved. The ST09 g5 worktree must also remain until ST09-R closes because
it holds about 2.1 GiB including ignored rehearsal evidence directly named by
the lifecycle record; its 71 Git-visible changes are recoverable from the
verified 237-file dirty checkpoint, but not every ignored run is archived.

Three worktrees have disposable dirt: ST07 has one uncommitted proof-wording
edit not used by later accepted heads; detached PF-R7 g6 has only three
untracked vendor symlinks; E3 has three coordination overlay edits which must
not enter integration and whose component commit is already included in the
I base. The old ST09 side worktree is also disposable as an explicitly
unapproved thin implementation superseded by g3/C0/I, although its 27 exact
uncommitted file blobs are not preserved in Git; discard it only if retaining
that obsolete prototype has no forensic value. No deletion or cleanup was
performed.

## Pointers

- `docs/agents/eng/2026-09-30_2045_st09-side-branch.md`
- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/BOUNDARY.md`
- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/MANIFEST.json`
- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
