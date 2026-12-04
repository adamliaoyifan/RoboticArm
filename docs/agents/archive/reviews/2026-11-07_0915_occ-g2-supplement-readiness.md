# 2026-11-07 -- G2 补采就绪复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

接受整体 NOT-ALL-PASS、历史输入无摘要不能倒推的结论。尚不接受“仅补 A0 和 deadline 即可闭合”的补采范围：既有 F07 事实级验证仍未实现，而且 A5 替代规则被放宽。应先离线完成判官与采集字段清单，再使用一次完整采集预算。本轮没有运行 ROS 或产品，只核对补采计划与相关判官代码。

## Findings

1. F07 尚未闭合：judge.recompute_case 允许任意 case-scoped integrate 等行替代各腿事实；正例仅凭 slot/identity matched 等标记；K01 仅核字段非空与在线 oracle_legs 标签，没有地图上的独立几何重算。实测 R03 全腿 PASS + 一条普通 integrate + identity matched 行，无 reset/resume/旧身份拒绝事实，judge_events=[]；K01 cells=-1、center=1e99、无地图与支持证据，仍 judge_events=[]。证据保存于 review_820921ce/controls.json。两例直接走真实函数，不是完整 CLI；不能据此声称实际产品错。它们覆盖的正是2350和0031已有 F07要求，不是新增门。
2. A5 替代前提被更改：merge_verdict._a5_gate 现只要求 superseder A1/A5 PASS，且 A0 不以 FAIL 开头。原约定要求 A0/A1/A5 全 PASS。把 A0 NE 写进 excuse 可作诊断记录，但不能据此签验收 A5 PASS；应保留条件成立的局部检查结果，将验收门标 NE，直到替代证据有效性获证。整体 A0 NE 虽阻止了总通过，仍不应无审批改变单门含义。
3. deadline 缺字段已在矩阵中列出，但判官仍用 if deadline，缺字段静默跳过。旧数据应对应未评；下一轮必须记录并强制核验 request_start、absolute_deadline、terminal 三时刻及同一单调时钟域。不能在请求结束后生成 deadline，或在重试时重置原绝对预算。

## Acceptance

沿2350统一清单继续，不再按单个反例修补：

- 采集前列齐每个必需 case/subprobe 的事实载荷、身份与请求关联、顺序断言。R03 六步、R05 停靠/重置/提交与 R12 恢复各自核实；K01及约定候选范围用归档全候选和地图/策略独立 oracle。缺事实明确 NE，不得以任意同case行代替。
- 补采矩阵增加上述事实载荷缺口及 deadline 必需字段；先对现有归档做载荷盘点，已有数据复用，缺失字段纳入下一轮一次采集。
- 四类运行输入含所有 hull/profile 实际使用变体都入冻结 store；探针关联实际进程/实例/加载输入与冻结摘要。冻结、运行、判官三方闭包明确。
- 先离线坏载荷控制和短链非计分预演证明这些字段能产生且判官能拒绝缺失/错配，再冻结采集工具与产品，进入完整184 ID运行。失败留档、版本变化重新冻结，不能补写旧运行事实。
- 恢复 A5 原替代门槛。保持旧 ALL PASS 撤回、旧失败不变；当前总体 NE 不判产品失败。

约2.6h仅为执行方估算，4h是预算，不是目前已验证的新采集时长。对全部用例共同缺失历史输入身份的情况，一次完整重采有依据，但现在不宜先启动后修判官。

## Pointers

- docs/agents/reviews/2026-11-06_2350_occ-g2-complete-judge-audit.md
- docs/agents/reviews/2026-11-07_0031_occ-g2-f01-f10-closure-review.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/SUPPLEMENT_MATRIX.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_820921ce/controls.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
