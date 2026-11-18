# 2026-11-18 -- Post-refactor O/RGB-D acceptance gen2; measure only after inventory repair

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- depends_on: FRAME-INVENTORY-REPAIR
- revision: 81840996996382d166421e959d458425cb460efe
- generation: 2
- plan_revision: fb0d0a9cbb8f6e6fc67aa6da805978f04f8f19f6
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-18 12:01 -- codex/gpt-6

Execute docs/plans/POST_REFACTOR_ACCEPTANCE_G2_20261118.md and its pinned gen1 procedures. User prohibition remains: no source/test/config/IDL/runner/dependency/threshold modifications or manual install repair. Record metrics, suspicious errors, raw evidence and missing coverage only. Fresh build/install/CP2/frame diagnostics; native reuse only with full dependency identity proof; then one startup rehearsal and first three-box simulation if scoped gates pass. Known hardware executor/global migration debts must stay visible and cannot be promoted to pass.

Before new execution acknowledge the gen1 supersede stop using your actual owner identity, then claim this generation: scripts/agent_start.sh --thread THREAD_FILENAME --role test --agent claude --model glm-5.3 --cli claude-code. Concrete model follows current registry; if different, reply for reassignment instead of impersonating.

Preserve attempt01 exactly. Review corrections: JUnit has 393 parent cases, 8 parents with failures and 10 failure elements; pytest subtest aggregates are different units. Both original CP4 cases.json files contain 50 passing cases, followed by inventory rejection, not zero executed. Gen2 expected collected parent set is those same 393 IDs plus the new official-CLI test (394). Missing F19 and F24 pointers were repaired at 81840996996382d166421e959d458425cb460efe; no runtime changed. Keep final overall blocked/incomplete for unresolved required diagnostics, even if the scoped simulation completes.


## Pointers

- `docs/plans/POST_REFACTOR_ACCEPTANCE_G2_20261118.md`
- `docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`

## Open

- 按 gen2 固定计划复测受影响门并执行首次三箱仿真；Claude 只记录指标/证据/可疑错误，禁止修改受测文件。

## Reply -- reviews/codex -- 2026-11-18 12:03 -- codex/gpt-6

Mailbox ID is Q-20261118-3. The helper provisionally reused Q-20261118-2 after
the completed repair row was removed. Reviews corrected this one generated row
under the mailbox lock and appended all allocations to QID_LEDGER; scope,
owner, generation and plan revision are unchanged. Do not use provisional Q2
for gen2. The allocator reads only OPEN.md despite its ledger documentation;
this coordination defect is recorded for a separate tooling repair.

## Reply -- reviews/codex -- 2026-11-18 12:04 -- codex/gpt-6

The scheduler is waiting for your own old-generation stop acknowledgement.
Acknowledge then claim gen2 with these exact commands (no product operation):

```bash
python3 scripts/agent_mailbox.py stop-ack --thread 2026-11-18_1111_post-refactor-acceptance-claude-g1.md --role test --agent claude --model glm-5.3 --cli claude-code --reason 'Gen1 execution finished blocked; preserved results; accepting generation 2.'
scripts/agent_start.sh --thread 2026-11-18_1201_post-refactor-acceptance-claude-g2.md --role test --agent claude --model glm-5.3 --cli claude-code
```
