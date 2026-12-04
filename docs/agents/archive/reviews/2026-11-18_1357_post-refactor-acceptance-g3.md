# 2026-11-18 -- Gen3 dispatch after three-class prerequisite repair

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Repair df5c4e5e passes its offline scope, with evidence at 2d07d1b7.
Dispatched Q-20261118-5 to test/claude/glm-5.3 under the standalone gen3 plan
4381bea480f4f1006379e0a1119157f9e35fabad. This is queued file-based work;
no Claude claim or new simulation result is presumed.

## Acceptance

- Existing inventory retirement and PF-A1 removals are revalidated; no retired
  implementation is restored. Official healthy/negative controls remain sensitive.
- Production rehearsal is bounded by wall time, retains all failed attempts and
  refuses unsafe/unrelated failures. Its 18 actual-CLI controls use a synthetic
  producer and cannot certify real Gazebo startup/capture/teardown.
- The existing regression skill now carries current-consumer retirement,
  rehearsal/scoring separation, causal uncertainty and immutable handoff guidance.
- Gen3 freezes 455 parent identities and the unchanged carryon×3 O/RGB-D workload.
  One scored-start budget; explicit zero-product pre-driver startup exception;
  no edit authority for Claude. Scoped and whole-project verdicts stay separate.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| ACCEPTANCE-PREREQUISITE-REPAIR g1 | codex/gpt-6 | FRAME-INVENTORY-REPAIR | c8a07a08 | Coordinator, experience and prerequisite revalidation | pass, offline only | 60 unchanged parents plus 18 final CLI controls, official frame/PF-A1 controls, skill/document checks | df5c4e5e; evidence 2d07d1b7 |
| O-RGBD-INTEGRATION g3 | claude/glm-5.3 | FRAME-INVENTORY-REPAIR, ACCEPTANCE-PREREQUISITE-REPAIR | 2d07d1b782b6e5df486cc7a45a6ff61575ac9d3f | Read-only current O/RGB-D simulation | Exact CP0-CP7 in pinned plan | 455 parents, identity-proven native reuse or 11 fresh fixtures, diagnostics, wall-budget startup and first scored three-box | Pending Claude execution |

## Risks

- The underlying vendor URDF request cause is not isolated or repaired; matching
  symptoms do not prove the absence of a refactor regression.
- Source/capture/residual uncertainty stops retries. Product failures cannot be
  retried away. Current scoped safety obligations are never waived as old debt.
- Global migration/hardware debt remains incomplete; it cannot turn green through
  scoped simulation success. Unknown selected-path dependency impact blocks.
- Only stale file-based Claude registration is known. Gen2's owner must acknowledge
  its supersede stop before claiming gen3; the dispatcher cannot impersonate it.

## Verification

- Passing repair thread completed via agent_complete.sh before gen3 dispatch.
- Gen2 marked superseded via agent_mailbox.py, preserving its Claim/blocked Result
  and original attempt02 unchanged; gen3 carries exact immutable plan/base/deps.
- Q4 (completed repair) and Q5 (gen3) were reserved under the mailbox lock using
  both QID_LEDGER and OPEN. This avoids the previously recorded notify-helper
  allocator defect without expanding this task into a coordination-tool repair.
- Scoped whitespace, local pointers and global agent contract are checked in the
  dispatch evidence. Existing unrelated working-tree edits are retained.

## Pointers

- docs/plans/POST_REFACTOR_ACCEPTANCE_G3_20261118.md
- docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md
- docs/agents/eng/2026-11-18_1333_acceptance-prerequisite-repair.md
- docs/status/evidence/acceptance_prerequisite_repair/20261118/verification.json
- docs/status/evidence/post_refactor_acceptance/20261118/dispatch_g3.json
- .agents/skills/elfin-regression-closure/SKILL.md
