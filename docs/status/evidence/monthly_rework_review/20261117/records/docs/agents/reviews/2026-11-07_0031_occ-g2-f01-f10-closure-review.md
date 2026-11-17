# 2026-11-07 -- F01–F10 统一修复闭合复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

对 113c03ae 复核上一份完整清单，不新增验收范围。合并器 selftest 11/11 实跑通过；实际 VERDICT_v3 的 A5 合并为 PASS。来源绑定、必需腿集和接线负例全集有实质改进，但“F01–F10 全闭合”的声明不成立：多项只修了最小反例，原 Acceptance 的事实核验未实现。当前 v5 ALL PASS 不足以证明完整冻结验收。

本轮复现八个剩余反例（另有真实 A5 健康控制），均为真实函数路径、内存/临时目录数据，不是产品运行，也不是所有反例都走完整 CLI。原归档没有改动；以下不是断言真实产品失败。

## Findings

| 原编号 | 本轮确认的改进 | 未闭合内容与证据 |
|---|---|---|
| F01 | 四子检查集、部分状态/issue 一致性已检查 | headline='FAIL: unexpected corruption'、detail 全 PASS 时，两个失败子检查名称集合都为空，A5 返回 PASS。不能用从字符串抽取到空集合代表没有失败。 |
| F02 | canonical archive、账本 SHA、拒影子与重复来源 | product_source_sha256 只取 G/C1/O_CONTROL.packages；实际 O_CONTROL 没有 packages，因此 O 身份贡献始终为 {}，没有覆盖固定 O 安装库/二进制。合并器还未消费工具依赖复用边界、配置/输入政策一致性。此为静态定位，不声称当前 O 已改变。 |
| F03 | 必需 subprobe 全集、FAIL 优先已实现 | 本轮未复现旧主缺陷；应保留现有修复，不重开产品行为。业务腿是否真实发生由 F07 负责。 |
| F04 | 零探针、缺文件、缺 module/executable 种类拒绝 | 两种 probe 并非各角色/进程实例覆盖。输入新增代码只检查 stem∈known；known[stem] 的 sha256 从未使用，也没读取帧字节。实测 MANIFEST 引用不存在的帧、摘要为 deliberately-invalid，integrate ID 匹配即 A0 PASS。TF/外置配置内容闭包仍缺。 |
| F05 | 核验报告绑定 freeze_sha256 | 未绑定当前归档、账本/探针摘要及实例覆盖。同一 freeze 下其他运行的报告仍可挪用；实测只提供 verdict=PASS 和正确 freeze_sha256、没有 run/probe 绑定，_freeze_gate 返回 PASS。 |
| F06 | 必需 wiring ID 全集、规则命中、正式 known_ids 接线增加 | judge_archive 仍用 known_ids or None，fixture 清单缺失/空时会关闭输入验证而非具名失败。w13 证明非空集下的路径，未覆盖空集退化。 |
| F07 | 必需腿名、oracle 标签集、坐标字段名、部分拒绝词限制 | 未独立验证事实。实测 R03 全腿 PASS 标签加一条 BROKEN identity matched probe，无 reset/resume 事实仍无问题；K01 几何字段全部 None 加合法 oracle 腿名仍无问题；R05 message=BIN_FULL 且 state=REFUSED 绕过新拒绝词约束。deadline 缺失、完整身份/请求/子步骤 join、全候选独立 oracle 仍未兑现。 |
| F08 | 固定必需 suite 名称、数量、实际 JUnit 摘要比较 | _frozen_regression_digests 与 recorded 读取同一个待验 TEST_SELECTION，比较恒等；没有独立固定的 selection 摘要/nodeid 集。实测所有测试替换成等数量 unrelated testcase，并更新该清单自身摘要，回归门 PASS。 |
| F09 | 有 case join、有非空 fixture_hashes 检查 | 未验载荷实际摘要及原 case 对应，未要求 terminal/outcome 的合法状态。实测 unrelated case 的 terminal/outcome/request 均 FAIL，fixture_hashes={'count':1} 且无输入文件，重放门仍 PASS。代码注释承认缺逐输入摘要却仍返回 PASS，必须改为 NE，不能靠命名 limitation 豁免必需证据。 |
| F10 | 合并器参数与重复 JSON 键检查改进 | judge/a0 仍直接 json.loads，未使用统一严格加载；畸形类型处理仍不统一。此项是上一轮入口范围内未完成，不要求重跑产品。 |

## Acceptance

保持 2350 清单，停止将“旧最小反例翻拒”等同完整要求兑现。本轮剩余整改统一进行：

1. F01 使用结构化门状态，未知 FAIL headline 必阻断；F02 固定 O 用已冻结安装产物/库摘要参与产品身份，补同代兼容与复用边界验证。
2. F04/F05 逐角色/实例探针覆盖，输入/TF/配置实际字节与历史期望摘要核验；核验报告绑定 freeze、run、账本、probe 文件及内容。F06 空/缺 fixture 清单明确不通过。
3. F07 真正检查每个业务断言的载荷、完整关联、时序和 oracle，而非仅增加字段名；F08 以独立冻结的清单摘要/nodeid 集校验；F09 从原始字节和关联重算，缺历史摘要保留 NE。
4. F10 在判官、A0、合并入口统一严格 JSON/schema 校验。
5. 用本轮反例与前轮控制共同测试正式 CLI；健康对照须通过，坏输入须非零退出且具名命中规则。先离线重判现有归档；若缺业务原始载荷或历史输入摘要，输出最小补采矩阵。不得为保留 ALL PASS 而把缺失事实改成说明文字，不直接重跑184。

这批都是原 F01–F10 内的未完成项；本轮没有新增性能/实机/可靠性门。

## Verification

`python3 docs/status/evidence/occ_grid_consumer_compat_20261105/review_113c03ae/controls.py`

`python3 /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py --selftest`

前者保存八个坏输入未被拒绝及真实 A5 健康控制；后者11/11通过。未重验全部内容寻址对象，未跑 ROS，未修改产品。

## Pointers

- docs/agents/reviews/2026-11-06_2350_occ-g2-complete-judge-audit.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_113c03ae/controls.py
- docs/status/evidence/occ_grid_consumer_compat_20261105/review_113c03ae/RESULTS.json
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/judge.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/a0_verify.py
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
