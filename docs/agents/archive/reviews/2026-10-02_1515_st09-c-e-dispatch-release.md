# 2026-10-02 -- ST09 C and E dispatch release

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Superseded the preserved ST09 generation-5 claim under the user's explicit post-C0 dispatch instruction. Made ST09-C and ST09-E dispatch-ready and assigned both coupled certification/evidence boundaries to `codex-certifier/gpt-6`.

## Acceptance

- The generation-5 thread is `superseded` and absent from the open queue.
- ST09-C and ST09-E both have `dispatch_ready: yes` at base `ba0505dc0d5c180310ee778a5888771f5a8d9cde` and plan revision `7a31fc666d06358be43dc190abd1e3817b27027a`.
- Both tasks route to `codex-certifier/gpt-6`; the owner must claim each runnable thread before editing its owned files.
- The agent contract checker passes and no Gazebo process is active when the gate is released.

## Risks

- C and E remain separate lifecycle units and commits even though one agent owns both; their frozen file ownership and acceptance criteria remain unchanged.

## Pointers

- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
- `docs/agents/discuss/2026-10-02_1449_st09-c-certifier.md`
- `docs/agents/discuss/2026-10-02_1449_st09-e-evidence.md`
- `docs/agents/discuss/2026-10-02_1509_st09-c-e-dispatch-ready.md`
- `docs/plans/frame_migration_st09_parallel_execution.md`
