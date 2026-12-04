# 2026-11-18 -- Dispatch post-refactor acceptance without source edits

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Prepared the user-requested Claude acceptance task with an explicit no-source-edit
contract. Preserve current packaging and dependency deployment. Existing scripts
may build generated outputs; failures, suspicious observations and missing capture
are reported without repairs, threshold changes or automatic reruns.

## Acceptance

- Immutable source/dirty-state snapshot and production install identity gate.
- Fixed offline and O/native checks, global diagnostics, no-motion rehearsal,
  then one fixed three-box O/RGB-D campaign if prerequisites pass.
- Three-box completion is a finite functional sample, not a reliability estimate
  or capacity improvement. Missing metrics are explicitly not_evaluated.
- Evidence dump matrix, resource bounds, failure stopping, teardown ownership and
  exact procedures are in the plan. No hardware, G/Livox or extended capacity run.
- Claude reports only; a failed or incomplete acceptance must not be closed pass.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| O-RGBD-INTEGRATION | claude/glm-5.3 | none | e0fd763b3a2f2f77b4dded9489d7f08646870ac3 | Read-only CP0–CP7 | Exact plan matrix | Fixed offline/O-native, install, launch, startup, three-box | Evidence/report-only commit; zero protected-source changes |

## Risks

- Current install/source parity fails nine existing checker items; rebuild is a
  prerequisite, not a new full-chain pass. Stale generated retired IDL may remain
  after incremental build and must be reported, not removed by this tester.
- Shared worktree has other agents' modifications; capture bytes and detect drift.
- Claude registration is stale/file-only; mailbox dispatch does not prove receipt
  or execution. Actual Claim identifies the accepting worker.
- Concrete Claude route uses registered glm-5.3; no different model is assumed.

## Verification

- `git diff --check`: pass.
- `bash scripts/check_agent_contract.sh`: pass before and after dispatch.
- Fixed offline test inputs: all 14 declared paths exist; tests were not executed
  by the dispatcher. Acceptance execution belongs to Claude.
- Plan frozen at `4a5e2d087c42a232cf224645e1a57bfa92b5f25e`.
- `scripts/agent_notify.sh`: queued `Q-20261118-1`, integration generation 1,
  dispatch_ready=yes, to test/claude/glm-5.3.
- `python3 scripts/agent_scheduler.py --json`: this row is file-only, reason
  `no registered matching session`; no execution or receipt is claimed.

## Pointers

- `docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md`
- `docs/agents/reviews/2026-11-18_1103_install-boundary-audit.md`
- `docs/status/evidence/install_boundary_audit/20261118/check_install.json`
- `docs/agents/discuss/2026-11-18_1111_post-refactor-acceptance-claude-g1.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/dispatch.json`
