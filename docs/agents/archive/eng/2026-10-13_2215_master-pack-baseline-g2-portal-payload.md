# 2026-10-13 -- G2 portal payload chain: Cursor (blocked)

- completed_at: 2026-10-14T10:44:00+08:00
- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: MASTER-PACK-20261013
- subtask: BASELINE
- base_revision: e3a1968cd6f15a99c8f98ea16f0a02e78db0e585
- started_at: 2026-10-13T21:12:02+08:00

## Summary

G2 passes offline on the frozen 828-slot request: two cold-reset runs at 9ed7f96 (dirty 0, source==install) each returned a
fully certified route (slot 794 in 39.4 s search, slot 793 in 56.7 s; certify 0.79 s / 0.70 s). The earlier "blocked" note was
superseded by the 2026-10-14 review. Fixed after review: scene-bound checker lifetime and complete scene digest; entry-chain
same-pose retreat twins; classifier XML/limits; scene-aware capture dedup; full certification capture. Slot-794 refusal replayed
exactly: PORTAL_TRANSIT sample 514/2702, 0.6 mm, planner knots all valid, so it is interpolation between knots, not scene/TF. Joint
edges now get dense knots and an interpolation check with the certifier's own sampling. Margin of run02 is 3.3 s; n=2, no
per-attempt rate claimed. Evidence: `docs/status/evidence/master_pack_recovery/2026-10-13_g2/verdict.md`.

## Pointers

- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/` (summary.json, verdict.md, final_run01/02, diagnostic/cert_replay_794)
- `docs/agents/reviews/2026-10-14_0952_baseline-g2-progress-review.md`
- `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`

## Open

- Branch `agent/eng/master-pack-baseline-g2` @ 9ed7f96 is not merged into master; integration is a reviews decision.
- No Gazebo, n=3 or SEED-CHAIN was run; G2 is not an online placement claim.

- Follow-up 2026-10-14: added the offline all-portals-rejected test (production admission chain, 0 edge submissions, UNREACHABLE, not BIN_FULL); the slot-794 replay source now points to `superseded_final_run02_0c8a470`. Test-only commit after 9ed7f96.

## Requirement

Historical task context: `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`. This is a provenance reference, not a new requirement.

> 用户已批准创建更高 generation 并派发给 Cursor。唯一验收计划为 docs/plans/master_pack_baseline_g2_portal_payload.md @ 72e775e611b40ebb754bae872cbf59c5846f6347，G2-0 至 G2-5 全部适用。先由 owner 对 2026-10-13_1639_master-pack-baseline-g1.md 执行 agent_mailbox.py stop-ack，再用 agent_start.sh 领取本线程；不得继续旧 G1 live/scored 范围。基于 e3a1968 的独立工作树实施，协调仍用主树 docs/agents。仅隔离 MoveIt domain 42 plan-only，累计占用上限 60 分钟，graph、原始 828 槽和原排序、60 秒路线预算、2 秒认证及原安全门不变。产品修复、测试、清环境安装、两次 cold-reset 完整 Select 回归、提交和证据由 cursor/grok-4.7 自行完成。无证据不先归咎 portal 忽略载荷；不通过缩箱、link1 豁免或 TF/Atlas/通道族切换换成功。复核缺失限位误判和场景去重边界。若必须修上游感知或更改冻结输入，报告具体证据与超范围决定，不盲跑。G2 pass 仅为冻结请求离线集成通过，不签 G1 原 B0-B6、两箱计分、n=3 或 S6/S7。证据必须保存到计划的新 g2 目录，不覆盖 G1。

## Result

Original note excerpt; retained as a historical claim, not a new task verdict.

> G2 passes offline on the frozen 828-slot request: two cold-reset runs at 9ed7f96 (dirty 0, source==install) each returned a
> fully certified route (slot 794 in 39.4 s search, slot 793 in 56.7 s; certify 0.79 s / 0.70 s). The earlier "blocked" note was
> superseded by the 2026-10-14 review. Fixed after review: scene-bound checker lifetime and complete scene digest; entry-chain
> same-pose retreat twins; classifier XML/limits; scene-aware capture dedup; full certification capture. Slot-794 refusal replayed
> exactly: PORTAL_TRANSIT sample 514/2702, 0.6 mm, planner knots all valid, so it is interpolation between knots, not scene/TF. Joint
> edges now get dense knots and an interpolation check with the certifier's own sampling. Margin of run02 is 3.3 s; n=2, no
> per-attempt rate claimed. Evidence: `docs/status/evidence/master_pack_recovery/2026-10-13_g2/verdict.md`.
