# 2026-10-15 -- Important unmerged worktree commits

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Enumerated current worktrees and commits absent from master a920f4bd. BASELINE G1,
G2 and G3 are one dependency chain, not three independent patches. No merge or
product edit was made. This inventory does not authorize every historical change.

## Priority Inventory

| Commit | Scope | Disposition |
|---|---|---|
| 5b414cb2 | Hardware dry-run skips GoToRobotPose, implements session detect port, adds trace metrics | Safety-sensitive separate review/port priority; git cherry confirms no equivalent patch; current driver still reaches goto before dry-run branch |
| e5d792b8 | inch20 baseline assets, prompts, typed Select driver, zero-voxel rejection | Required G2 predecessor; mixed assets/runtime, review dirty-master conflicts carefully |
| e3a1968c | Exact portal submission scene/ACM/goal and full Select capture/classifier | Preserve diagnostic/replay boundary alongside planner fixes |
| 3263f8ed | Payload-aware anchors, registration screen, staging/retreat handling | WIP commit; never take alone, later corrections required |
| 0c8a470b | Scene-bound checker/digest, entry-chain retreat twins, XML classifier, capture fixes | Corrects review findings in preceding WIP |
| 79404ff0 | Joint-knot densification and interpolation validation | Required for accepted G2 runtime chain |
| 9ed7f963 | Capture write failures recorded instead of crashing planning | Accepted G2 runtime tip |
| 56b2a41f | All-portals-rejected production-boundary negative test | Accepted offline review closure; test-only |
| 20d548b2 | G3 None-admission execution, traceback, runner/timing and B-gate tools | Separately review: G3 blocked, runner includes timing configuration changes |
| f912831c | Two ST09 rendering tools | Optional evidence visualization, no runtime need |

The dynamic-suction change was made after its earlier main merge. Its original C7
hardware gate remained deferred; historical reported unit tests are not fresh hardware
validation. Re-run focused and integration tests after adapting to today's driver.

## Exclusions and Limits

The b1de4cb detached worktree is already ancestral to master. Research STEP-BPP is
a separate Git repository, not a missing product worktree merge; its current HEAD
is 0e3bf90 and must remain isolated pending separate review. Uncommitted seed-chain,
asset and packing-scoring changes are not commits and are not included as accepted
merge candidates. Old archived branches without active worktrees were not fully
audited here. No full regression or service run was performed in this inventory.

## Pointers

- `docs/agents/reviews/2026-10-15_1123_master-merge-coverage.md`
- `docs/agents/reviews/2026-10-14_1124_baseline-g2-review-closure.md`
- `docs/agents/discuss/2026-10-14_1143_master-pack-baseline-g3-online-integration.md`
- `docs/agents/discuss/2026-09-15_2158_dynamic-suction-st3.md`
- `src/luggage_planning/scripts/hardware_pick_driver.py`
