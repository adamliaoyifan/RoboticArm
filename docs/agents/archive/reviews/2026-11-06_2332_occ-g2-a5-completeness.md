# 2026-11-06 -- G2 A5 完整问题集复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

6f7df195 的五项 selftest 实跑全部通过；v3 只列 K03/E4 替代，来源为 g2/run03。上一轮要求的结构化完整 A5 问题集仍未实现：当前只解析一个问题串，上游判官优先输出局部缺陷，能够隐藏全局缺陷。暂不能背书合并器的 fail-closed 声明。这是既有 A5 要求，不增加产品验收门，也不要求重采。

## Findings

judge.py:906 起计算 fail_ev、all_problems、reg、rep，却以 if/elif 仅输出首个失败。K03/E4 缺事件时，即使回归或重放也失败，源 verdict 仍只显示 K03/E4。merge_verdict.py 的 _a5_gate 将这一局部缺陷豁免后返回 PASS，无法知道被遮住的全局失败。

离线注入控制已复现：通过真实 judge_archive 分支注入局部 K03/E4 缺载荷与 required regression missing，再交给真实 _a5_gate；结果 published_A5 仅局部缺陷，merged_A5=PASS。此为接线层注入反例，不代表真实归档的回归缺失；本次没有修改产品或原判定，也未重验全部 CAS。

## Acceptance

源判官输出所有 A5 子检查及完整结构化 issues，分别记录 scope、rule、group/case（适用时）；合并器只豁免有明确替代证明的局部项，全局和未知项均保留阻断。对缺完整明细的旧 verdict，离线从原归档重算或保持未评，不能猜测仅一个问题。增加“局部可替代缺陷与全局失败同时发生”的接线控制，必须拒绝；保留合法局部替代通过控制。离线生成新源判定与合并判定即可，原归档与产品测试无需重跑。

## Pointers

- docs/agents/reviews/2026-11-06_2307_occ-g2-final-combination-check.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_a5_2332/counterexample.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/MERGED_VERDICT.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
