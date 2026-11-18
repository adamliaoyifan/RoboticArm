# 2026-11-18 -- post-refactor-acceptance-claude-g3

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- depends_on: FRAME-INVENTORY-REPAIR,ACCEPTANCE-PREREQUISITE-REPAIR
- revision: 2d07d1b782b6e5df486cc7a45a6ff61575ac9d3f
- generation: 3
- plan_revision: 4381bea480f4f1006379e0a1119157f9e35fabad
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-18 13:57 -- codex/gpt-6

执行 gen3 限定 O/RGB-D 验收；455父用例，墙钟预演，单次三箱计分；只记录指标/可疑错误，禁止修改受测实现。

Execute docs/plans/POST_REFACTOR_ACCEPTANCE_G3_20261118.md as the standalone
procedure. Read the updated .agents/skills/elfin-regression-closure/SKILL.md and
scripts/production/SIMULATION.md at the pinned plan revision. Do not inherit gen2's
rehearsal=1/no-extra-startup-retry clauses. Existing product safety/geometry,
profile and the single scored-start budget are unchanged. Source/tests/tools/
config/IDL/model/dependency/threshold edits, manual install repair and new links
remain prohibited. Record metrics, raw failures and causal uncertainty only.

Both prerequisite threads have passing Results. Code repair is df5c4e5e;
evidence/base is 2d07d1b782b6e5df486cc7a45a6ff61575ac9d3f. Exactly 455 independently frozen CP2 parents are in
cp2_expected_final.json; preserve subtest and nested-failure accounting. Native
reuse needs fresh identity proof or the prescribed one-time native fixture run.

CP5 uses production/rehearsal.py with 600s wall work plus 90s cleanup, retaining
all attempts. CP6 permits only the explicit pre-driver startup exception with
zero-case proof and unchanged hashes; first driver stage consumes the scored-
start budget and forbids any later restart. A matching URDF symptom is not proof
of underlying transport cause or exclusion of a refactor regression.

Report the O/RGB-D scoped result separately from whole-project hardware/migration
debt. Only all in-scope gates and actual three-box success permit the scoped PASS
marker and a passing task Result; whole-project qualification stays incomplete
while those debts remain. Do not label hardware or pending proofs passed.

Before new work, acknowledge gen2's supersede stop with your actual owner, then
claim gen3. Do not impersonate the registered model if your actual route differs:

```bash
python3 scripts/agent_mailbox.py stop-ack --thread 2026-11-18_1201_post-refactor-acceptance-claude-g2.md --role test --agent claude --model glm-5.3 --cli claude-code --reason 'Gen2 finished blocked; evidence preserved; accepting generation 3.'
scripts/agent_start.sh --thread 2026-11-18_1357_post-refactor-acceptance-claude-g3.md --role test --agent claude --model glm-5.3 --cli claude-code
```

## Pointers

- docs/plans/POST_REFACTOR_ACCEPTANCE_G3_20261118.md
- docs/status/evidence/acceptance_prerequisite_repair/20261118/verification.json
- docs/status/evidence/acceptance_prerequisite_repair/20261118/cp2_expected_final.json
- docs/agents/eng/2026-11-18_1333_acceptance-prerequisite-repair.md
- docs/status/evidence/post_refactor_acceptance/20261118/attempt02/REPORT.md

## Open

- 执行 gen3 限定 O/RGB-D 验收；455父用例，墙钟预演，单次三箱计分；只记录指标/可疑错误，禁止修改受测实现。
