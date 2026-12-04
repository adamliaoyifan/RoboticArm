# 2026-11-18 -- Read-only O/RGB-D acceptance generation 4

- status: superseded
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
## Claim -- test/claude -- 2026-11-18 19:30 -- claude-code/glm-5.3

- started_at: 2026-11-18T19:30:59+08:00
- claimed_generation: 4
- claimed_plan_revision: 08ef348e572af8a248896d13417384e59609590c
- claimed_dependencies: FRAME-INVENTORY-REPAIR=1,ACCEPTANCE-PREREQUISITE-REPAIR=1,RIGID-ATTACHMENT-REPAIR=1


## Result -- test/claude -- 2026-11-18 19:57 -- claude-code/glm-5.3

Executed the frozen plan read-only at HEAD c4b72876 (base 9e8781fa + 9
recorded docs-only paths); attempt01-03 untouched. Outcome: **blocked** —
scoped_verdict FAIL_INCOMPLETE.

CP0-CP5 all pass: 2191/2191 byte-equal to build04 canonical + DEPS
14666/14666 + helper/61-so freeze; build exit0 + install 264/264 + 12/12
retired IDL absent; frozen 515 parents collect+executed JUnit double-equal,
0 fail/error/skip, 153 subtests; native observations reused with fresh
all-equal identity proof (11 cases / 383 records / 46 pairs, new_runs=0);
baseline 50/50 + migration 27 pending + call_routes 0 (hardware_pick exit1
stays recorded debt, outside the selected composition); STARTUP_READY 1/1
with zero scored work and zero residuals.

CP6 (909.6s, one scored campaign, driver stage began → budget consumed, no
retry): **driver THREE_BOX_PASS** — 3/3 boxes complete, 14/14 stages pass;
the attachment repair held: exactly one injection_submit per box, native
attach/detach all CONFIRMED (0.68–1.11s inside shared 12s/9s bounds),
released identity == confirmed joint (49/68 + 105|130|155 child pairs);
GEN3's RIGID_PLUGIN_LOAD_UNCONFIRMED did not recur. **Runner exit1
INCOMPLETE**: box3's selected suction-input acquisition snapshot missed the
color image in its 1s ring (`selected_acquisition_complete=false`) → audit
SELECTED_ACQUISITION_INCOMPLETE + SELECTED_RAW_ACQUISITION_MISSING; on-disk
case-002 identity matches the selected gen-6 acquisition but is not the
inventory authority. Color-gap cause unknown from archive (no publisher-side
trace); not congestion evidence.

whole_project_verdict=incomplete (hardware executor + 27 pending migrations
as standing debt). Evidence: docs/status/evidence/post_refactor_acceptance/
20261118/attempt04/ (REPORT.md, summary/per_box/timing/issue_ledger,
8554-file ARTIFACT_MANIFEST.sha256, 1.3GiB). Maintainer next: color ring gap
root cause with publisher-side records; audit authority rule for captured-
but-unjoinable cases; re-score needs a fresh world/generation.
## Result -- test/claude -- 2026-11-18 20:08 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-18T20:08:54+08:00
- summary: GEN4 read-only: CP0-CP5 pass; CP6 driver THREE_BOX_PASS 3/3 with attachment repair confirmed, runner INCOMPLETE from box3 color-image acquisition capture loss; scoped FAIL_INCOMPLETE, whole-project incomplete
- evidence: docs/status/evidence/post_refactor_acceptance/20261118/attempt04

## Superseded -- reviews/codex -- 2026-11-19 01:09 -- codex/gpt-6

- transitioned_at: 2026-11-19T01:09:54+08:00
- old_generation: 4
- replacement: 2026-11-19_0109_final-qualification-claude-g5.md
- reason: GEN4 immutable FAIL_INCOMPLETE; user authorized prospective fixed-version GEN5 qualification.


## StopAck -- test/claude -- 2026-11-19 01:15 -- claude-code/glm-5.3

- acknowledged_at: 2026-11-19T01:15:00+08:00
- GEN4 remains immutable at scoped FAIL_INCOMPLETE (attempt04 evidence preserved); no re-score, no rerun, no edits to its artifacts.
- Owner state: no GEN4 process or Gazebo stack left running from that generation; no further GEN4 work will start.
- Proceeding to replacement generation 5 in 2026-11-19_0109_final-qualification-claude-g5.md (plan 3a49e1f28c2d6f64806d1917c4b540a7bcb26f8d).
