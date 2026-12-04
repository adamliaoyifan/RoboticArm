# 2026-11-06 -- G2 v4 结构化明细复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

七项自测实跑全过。实际两份 VERDICT_v2 的 A5 四子检查齐全：run02 三个局部缺口，ledger/regression/replay PASS；run03 四项 PASS。真实输入交给 _a5_gate 得 PASS，三项替代关系吻合。上轮首缺陷遮蔽问题已修正。A1 判官自证绑定判官树、A0 绑定采集字节的职责划分合理。

仍未完整满足“缺结构化明细不得通过”的既有规则：_a5_gate 只检查非空 dict，不验证四个必需子检查齐全；局部非 PASS 且 issues=[] 时循环零次，无阻断也无替代证明。

## Verification

对实际 VERDICT_v2 在内存做两项变异，未改原归档：删除 run02 的 regression 子检查，返回 PASS；保留 fail_evidence=INCOMPLETE_EVIDENCE 但清空 issues，也返回 PASS。证据在 review_a5_v4/controls.json。这些控制调用真实 _a5_gate；不是整套 ROS 或 CLI 运行，不代表真实归档存在这些损坏。

## Acceptance

在处理任何豁免前校验四个必需子检查存在、结构合法、状态明确；非 PASS 的局部检查必须有非空完整 issue 列表，每项 scope/rule/group/case 满足允许的局部规则，否则阻断。检查 headline 与明细一致性，PASS 携带失败 issues 不可略过；未知结构 fail-closed。将上述两个实际反例纳入离线控制，保留健康输入及合法替代通过控制。仅需离线工具修复与重判，不需产品重采。

## Pointers

- docs/status/evidence/occ_grid_consumer_compat_20261105/review_a5_v4/controls.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run02/VERDICT_v2/VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/run03/VERDICT_v2/VERDICT.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
