# 2026-11-18 -- Gen2 acceptance after bounded inventory repair

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Repair 81840996996382d166421e959d458425cb460efe changes only governance data,
nearby docs and an official-CLI regression test. Frame baseline now passes;
migration stays pending. Dispatch read-only Claude gen2 with no runtime edits.

## Acceptance

- Repeat fresh freeze/build/install, changed offline gate (394 expected parents),
  frame diagnostics, no-motion rehearsal and first formal three-box simulation.
- Reuse native 11/11 only through explicit source/binary/interface/fixture/env
  identity proof; record old evidence and zero new native runs separately.
- Preserve all gen1 limits and no-source-edit rules. Do not turn known hardware
  launch or global runtime-proof debt green to close the task.
- Keep parent/subtest units separate and correct the CP4 0/50 executed claim by
  a separate review, leaving original run files byte-identical.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| FRAME-INVENTORY-REPAIR gen1 | codex/gpt-6 | none | 5522e812faa30f4568666f6eab6fc676f31a982d | F19/F24 docs/data/test | pass, offline only | 17 parents/63 subtests, three CLI controls | 81840996996382d166421e959d458425cb460efe |
| O-RGBD-INTEGRATION gen2 | claude/glm-5.3 | FRAME-INVENTORY-REPAIR | 81840996996382d166421e959d458425cb460efe | Read-only simulation acceptance | Gen2 matrix with inherited gen1 gates | Fresh changed gates and startup/three-box; hash-proven native reuse | Claude evidence/report-only commit; pending execution |

## Risks

- Missing hardware executor can affect the included hardware_packing launch;
  outer --show-args alone does not cover it. Hardware remains unqualified.
- All 27 global frame adoption obligations are pending; offline geometry success
  does not close them. Preserve incomplete overall verdict for unresolved gates.
- Shared-worktree changes can invalidate reuse or a frozen campaign.
- Dispatch is file-based; no matching live session or receipt is presumed.

## Verification

- Repair passed at `81840996996382d166421e959d458425cb460efe`; exact gen2 plan
  frozen at `fb0d0a9cbb8f6e6fc67aa6da805978f04f8f19f6`.
- Gen2 mailbox is `Q-20261118-3`; gen1 is superseded with original blocked Result
  preserved. Scheduler awaits Claude's stop acknowledgement before new claim.
- Notification helper reused provisional Q2 after repair completion because it
  scans OPEN only. Corrected that generated row's ID under the mailbox lock and
  appended allocations to the ledger; no source-tool change made in this task.
- Communication contract and whitespace checks pass. Dispatcher did not launch
  simulation, hardware, or a new native campaign.

## Pointers

- `docs/plans/POST_REFACTOR_ACCEPTANCE_G2_20261118.md`
- `docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`
- `docs/agents/eng/2026-11-18_1151_frame-inventory-retirement-repair.md`
- `docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/dispatch_g2.json`
