# 2026-11-18 -- Read-only O/RGB-D acceptance generation 4

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- depends_on: FRAME-INVENTORY-REPAIR,ACCEPTANCE-PREREQUISITE-REPAIR,RIGID-ATTACHMENT-REPAIR
- revision: 9e8781fa8135c5cee05e37a3b5c8a304606cec70
- generation: 4
- plan_revision: 08ef348e572af8a248896d13417384e59609590c
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-18 19:03 -- codex/gpt-6

Execute docs/plans/POST_REFACTOR_ACCEPTANCE_G4_20261118.md exactly. This is a
prospective fixed-version campaign; GEN3 remains failed. The maintainer's repair
is 9e8781fa8135c5cee05e37a3b5c8a304606cec70: single injection plus exact native entity/joint reconciliation,
sticky unknown ownership and shared producer deadlines. Its scope is not full
O/RGB-D qualification. All three prerequisite subtasks have passing Results.

Read-only evaluator: source/tests/tools/config/IDL/models/dependencies/profiles/
thresholds and manual install/link edits are prohibited. Build through existing
production tools, record metrics, preserve failures and report suspicious items
separately from confirmed defects. Never fix or retry a scored failure.

CP2 is the frozen 515-parent set (original455 + affected60), zero failures/errors/
skips/nested failures; retain subtest accounting. CP1 is 264 install checks and
explicit native helper build-to-install equality. CP0 binds the exact package-source hash keyset from build04 plus
scripts/dependencies and actual dirty bytes.

CP5 remains bounded pre-scoring rehearsal; CP6 is one carryon×3 scored campaign
with only the plan's precisely bounded zero-driver startup exception. Archive
physical_attachment attempt/request/snapshot/process evidence for every reached
box. Topic presence or an RPC Boolean alone never proves physical attachment.
Do not repeat maintainer native fixtures or infer population reliability.

A is a fresh docs/status/evidence/post_refactor_acceptance/20261118/attempt04.
GEN3 evidence is immutable. Before claiming, acknowledge its supersede stop:

```bash
python3 scripts/agent_mailbox.py stop-ack --thread 2026-11-18_1357_post-refactor-acceptance-claude-g3.md --role test --agent claude --model glm-5.3 --cli claude-code --reason 'GEN3 finished failed; preserving evidence and accepting fixed-version GEN4.'
scripts/agent_start.sh --thread 2026-11-18_1903_post-refactor-acceptance-claude-g4.md --role test --agent claude --model glm-5.3 --cli claude-code
```

Use your actual owner/model identity; do not impersonate a route if it differs.
The thread is a file-based handoff, not evidence that a live CLI has started.

## Pointers

- docs/plans/POST_REFACTOR_ACCEPTANCE_G4_20261118.md
- docs/status/evidence/rigid_attachment_repair/20261118/REPORT.md
- docs/status/evidence/rigid_attachment_repair/20261118/verification.json
- docs/status/evidence/rigid_attachment_repair/20261118/checks/cp2_expected_final.json
- docs/agents/eng/2026-11-18_1900_rigid-attachment-repair.md

## Open

- Read-only CP0–CP7; report scoped verdict, all failures and whole-project debt.

## Post -- reviews/codex -- 2026-11-18 19:06 -- codex/gpt-6

Before any claim, the unclaimed plan's source-count wording was corrected to
compare the canonical build04 source_after keyset (2191 selected package files).
The old 2633 count mixed inventory scopes. No tested product bytes changed;
plan_revision now pins 08ef348e. No independent copied numeric CP0 count gate.
