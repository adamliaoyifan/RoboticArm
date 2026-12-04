# 2026-11-05 -- OCC comparison run793 收口复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

判定 request_changes。认可执行已归档与 G 消费者 BLOCKED 的明确披露；不认可“工具/数据有效性 PASS”及 B3 完成口径。以下均按已冻结 aae3ef94 合同判断，不新增验收项，不重开自研结构或 OctoMap reset 历史验收。15f56d73 的工程 Result 不等于比较验收闭合。未修改产品、原始工件或运行新评分。

## Findings

1. **B3 执行不满足现有发送/截止合同（§2.3、§3.2、§5.2）。** `worker_g.py:219–298` 将全部输入和查询排序后同步串行完成，无 120s 停止发送或 150s 截止执行；最后只是记录 drain_deadline。`o_driver.cpp:110` 起同样串行。抽查 `B3/deploy_chamfer_b00_c30000/G/window/events.jsonl`：t0=4440666919980704，末终态=4442114362191083，跨度 1447.442210379s；481 个请求在 t0+150s 后才发送，却仍记 OK。这不是合同中的开放环压力结果，不能归因为后端达不到吞吐。B3 应保留为不合规串行诊断，目标开放环能力 NOT_EVALUATED；截止/终态不合规属于工具缺陷。

2. **C7 存在确定的错聚合，不只是缺样。** `statsig.py:219–260` 的 send_p95 使用 actual_send−t0，而非 actual_send−planned；它也用 actual_send 划分 queries_in_window / queries_in_drain，没有按终态划分且后者没有 150s 上限。load_delivery_valid 没有完整检查两条流的发送数量和各自 P95。O 不记录 window_start，导致 t0 缺失。报告中 G 的百万毫秒数不能当作真实迟延 P95，O 的空值不能据此判断真实发送资格。按 §8 C7 应为 FAIL，受影响指标必须撤回后离线重算；缺字段时具名 NOT_EVALUATED，不补造时间。

3. **正式判官与负例检查脱节（C1/C6/C8）。** `judge.py:235–241` 仅以 B3 汇总行数 ≥12 判 C6 PASS，未验证预期 ID、截止、身份、完整终态。`check_terminal_deadline`、`check_expected_ids` 等虽在 negatives 中单独测试，但正式 judge 路径没有调用这些检查。15/15 单函数负例拒绝不足以证明正式磁盘判官会拒绝坏 run。另 C7 仅以存在 recomputed 判 PASS；C0 读取外部 `/tmp/occ-compare-g3/prep/MANIFEST.json` 并信任 FREEZE.problems，而非独立验证归档版本；C8 仅按所列文件存在数量判定。由此撤回工具整体 PASS；C1/C6/C7 有已确认缺陷，C0/C8 的完整合同满足性尚未证明，不据当前 verdict 扩大背书。

4. **报告完成度及范围需纠正。** 原报告 B3 O 每组为 239 个 OK query，而非 240 个全 OK；抽查 deploy_chamfer_b00 首请求 b3q:0 为 ERROR/NO_DATA、bound_prefix=-1，原生无数据须保留并按合同归一。C5 的实现只要 ≥12 行有效就 PASS，不能代表每组双侧均完成；G 缺 validity 时双后端 B2 仍 BLOCKED，O 单侧结果可单列。O 的离线 ROS/solver 链证据不能表述成生产部署就绪。B1 数值保留为待判官完整复核的数据，不据本次有限审查直接宣告其全部无效或全部可信；尤其禁止跨组汇总成统一算法加速比。

## Acceptance

返修范围一次列明，沿用原合同：先修工具发送/截止/统计及正式判官的 C0–C8 实际校验路径，把既有 15 类变异与正常控制送入正式磁盘判官入口。以现有 run793 作为确定的反例，要求拒绝其 B3 截止与错统计口径；不得修改 run793 以得到 PASS。重新输出到新目录，能从原账本恢复的指标离线重算，缺证据部分标 NOT_EVALUATED/INCOMPLETE_EVIDENCE。检查 SUMMARY、VERDICT、junit 与报告结论一致。此前单函数测试保留，但不替代正式入口测试。

随后才评估补采：工具按合同完成非计分预演，冻结新 T；只补无法从现有数据恢复且确需闭合的受影响矩阵，保留原失败，不全量盲跑、不挑通过轮。若暂不补采，则报告保持比较未完成。G 最小 reset-validity 产品实现另立任务、另冻新版本；不得纳入当前工具返修或冒充 a4ac889e 原产品，修复后才做依赖它的消费者/B2 验证。共同集成继续 BLOCKED，无 master 合入。

## Verification

只读核对冻结合同、Result、FINAL_REPORT、正式 judge/negative/statsig 与 G/O B3 执行代码，独立解析一组两侧原始 B3 事件。没有执行完整独立判官，未对所有 B1/B2 候选几何及输入哈希完成逐件认证；本结论限定为已确认的阻断项，工具返修须按原合同整体自查而非只修这些代码行。

## Pointers

- docs/plans/OCC_DUAL_BACKEND_DATA_ACCEPTANCE_G3_20261104.md
- docs/agents/discuss/2026-11-04_2200_occ-dual-backend-compare-claude-g3.md
- docs/status/evidence/occ_dual_backend_compare_20261104/run793/FINAL_REPORT.md
- docs/status/evidence/occ_dual_backend_compare_20261104/run793/B3/deploy_chamfer_b00_c30000/G/window/events.jsonl
- docs/status/evidence/occ_dual_backend_compare_20261104/run793/B3/deploy_chamfer_b00_c30000/O/window/events.jsonl
- /tmp/elfin-occ-compare-g3/scripts/occ_compare_g3/judge.py
- /tmp/elfin-occ-compare-g3/scripts/occ_compare_g3/statsig.py
- 15f56d73fc48ae1e6b3d5a56d921996d71467211
