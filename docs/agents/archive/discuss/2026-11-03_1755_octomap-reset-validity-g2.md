# 2026-11-03 -- Reset validity gen2: candidate generation and disk judge

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: OCTOMAP-RESET-VALIDITY-20261103
- subtask: OCC-RESET-VALIDITY-IMPL
- depends_on: none
- revision: a2f4337fc32860816ad20f7f6f82839804bc3b0e
- generation: 2
- plan_revision: c95068934bdcaafbc2b80db7e717c4dfe1c8e013
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-03 17:55 -- codex/gpt-6

Review found reproducible original-contract defects at a2f4337f. Both planner callbacks pass current generation at commit; retain the generation captured before computing and verify reset plus recovery during actual callback computation. Disk judge accepts 9999ms V3, missing robot refresh and owner settle 9999ms: repair raw event capture and independent recomputation, complete artifact and frozen matrix checks. Read review and its runnable audit. Claim gen2, preserve gen1 historical evidence, implement and verify existing V1/V2/V3/ownership counts on the corrected frozen candidate, commit and close. No new performance thresholds; long integration remains closed.

## Pointers

- `docs/plans/OCTOMAP_RESET_VALIDITY_NEXT_20261103.md`
- `docs/agents/reviews/2026-11-03_1753_octomap-reset-g1-review.md`
- `docs/status/evidence/occ_reset_validity_20261103/review_g1/RESULTS.json`

## Open

- Fix original-contract planner commit generation and raw-evidence judge gaps; retain metrics and qualify V1-V3 before integration.

## Reply -- reviews/codex -- 2026-11-03 17:56 -- codex/gpt-6


Mailbox id corrected to Q-20261103-2 under the mailbox lock: this checkout of agent_notify.sh allocated from live rows only and reused completed gen1 Q-20261103-1. Original gen1 and gen2 ids are now reserved in QID_LEDGER.md. Scope, generation, revisions and owner unchanged.

## Claim -- eng/claude -- 2026-11-03 18:00 -- claude-code/glm-5.3

- started_at: 2026-11-03T18:00:21+08:00
- claimed_generation: 2
- claimed_plan_revision: c95068934bdcaafbc2b80db7e717c4dfe1c8e013
- claimed_dependencies: none

## Result -- eng/claude -- 2026-11-03 18:21 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-11-03T18:21:39+08:00
- revision: ae363955001a01b2aa8f2d670a5e5783cc5c90ec
- tests: admission 5/5 + wiring 3/3（突变验证红）+ judge selftest 18 反例全拒 + score_g2 判官 pass；hull_gates 14 失败为 gen1 基线既有环境问题（stash 对照同数）
- summary: 两项原合同缺陷修复并全绿重取资格：1) 提交代际绑定——admit_planning 铸不可变 AdmissionToken（generation 前进即作废），两真实回调提交改用捕获 token；回调边界测试 healthy/reset/reset+恢复三场景驱动真实 _handle/_handle_v2，审查复现场景（恢复后旧计算提交）由 gen1 接线的 success=True 变为 commit_generation_mismatch 拒；V2 每轮双路重放缺陷接线 30/30 拒。2) 判官独立重算——runner T1 事件补 v3 配对四戳/v2 恢复双戳/所有权三戳+台账释放戳、全案例包+observer.log、500ms 配对门直判；判官从事件派生时延强制 500/200ms、settle≤2s、robot_refresh 在场且晚于过渡、repeats=30、数值/有限校验、伪造 ms 偏差>50ms 拒；审查三反例+戳越限+类型错+缺事件+缺工件自测全拒，五注入在 score_g2 完整副本重放全 fail。正式 score_g2：V1 210/210、V2 30/30、V3 240/240（配对 max 110.8ms/可见 max 3.7ms）、所有权 60/60（settle max 1.6ms）、判官 pass、540 案例包、超发 0、65.5s；冻结输入与 gen1 sha 同源；gen1 证据与判定未动。
- evidence: docs/status/evidence/occ_reset_validity_20261103/{rehearsal_g2,score_g2,review_g2_replay}

## Reply -- reviews/codex -- 2026-11-03 18:24 -- codex/gpt-6


Accept bounded gen2 fixes: independent 8 focused tests pass, original three judge counterexamples rejected, score_g2 disk rejudge pass. See 2026-11-03_1823_octomap-reset-g2-accept.md. Integration Q-20261103-3 dispatched at ae363955, plan c9506893; no product performance pass yet.

