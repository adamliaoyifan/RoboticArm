# 2026-11-08 -- OCC 不收敛原因与产品状态总结

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- model: unknown
- role: reviews
- agent: codex
- cli: codex
- status: done

## Summary

当前主瓶颈是验收系统没有稳定地把真实边界事实传递到最终判定，而非已证明两后端持续出现新故障。但 G 的观测 known-free 正例和两侧候选几何合法性仍未闭合，不能把所有问题归为工具。保持兼容总验收 BLOCKED/NOT_EVALUATED，不撤销此前各自独立、限定范围的验收。

此次只读核对既有计划、评审、收口与工作树。工具 HEAD 已从上轮复核 5667a427 前进到 c02dc368；后者未在本总结中完成行为复核，不能将旧发现直接称为新 HEAD 未修，也不能因新提交标题认定闭合。没有运行 ROS、性能或产品补采，没有修改产品和旧证据。

## 不收敛的机制

1. 先采集后形式化：抽象验收要求未在首次运行前落实到公共事件 schema、逐 case 断言和失败传播。后续发现必需字段缺失，只能 NE 与补采。
2. 修 helper 没修全路径：多次函数能拒反例，但驱动未写字段、加载错误未进门、NE 被过滤或合并器豁免。模块实现不等于系统接通。
3. 同一事实多套判定：case 终态、独立 oracle、组问题、门状态、逐 ID 清单、合并器各自处理结果。180/4 与正式 VERDICT 的 FAIL 并存，是信息丢失而非统计波动。
4. 控制不能区分好坏：健康对照已有全局 FAIL/NE，却用任意非 PASS 证明坏归档被拒；helper 检查又被报告为正式 CLI 接线。
5. 为保留旧结果持续增加替代机制：节约重跑成本的意图合理，但 source/freeze/工具代次/例外/局部缺口的合并复杂度不断增长。judge.py 当前 2638 行，merge_verdict.py 712 行；行数不是缺陷证明，但职责集中与多套聚合路径已增加评审难度。
6. 语义问题被总绿目标遮蔽：G K01 零 free 与候选边缘交叠应成为直接诊断对象，却被单列后继续生成近乎全 PASS 清单。
7. 评审节奏同样有责任：前期围绕当轮反例逐个复核，完整要求到实现的审计较晚，未足够早地区分实现正确性、业务事实完整性与报告正确性。虽然很多规则来自原合同，其可执行定义晚到仍造成真实返工成本。

## 产品现状

| 层次 | 已有成果 | 当前边界 |
|---|---|---|
| G 结构整理 a4ac889e | 独立结构验收 PASS；30 组行为对照；四个 surface_columns 样本受控测量无超过 10% 回归 | 不是双后端性能、RSS 或实机结论 |
| G 兼容产品 3b614c27 | validity/reset_v2、完整 epoch、事务竞态保护已实现；真实链调用和测试有证据 | 完整生命周期/消费者总验收未签；G K01 观测 known-free 正例未证 |
| O 固定产品 cbdd5364 | 既有独立后端/reset 战役有范围明确的验收；共同消费者链真实执行过 | 不等于本轮共同消费者全部通过；重启身份与候选合法性仍按本轮要求判断 |
| 共同 C1 | epoch、admission、token 双检、时间属性、桥 v2 等实质产品改动已交付 | E4 停靠不是完整运动规划；正式总验收未闭合 |
| 比较与集成 | 两套实现均在独立工作树 | 没有可引用的公平速度排名；未共同合入 master；未完成本任务实机/Gazebo 验证 |

G 工作树 /tmp/elfin-occ-grid-consumer-compat-g1；C1/T1 /tmp/elfin-occ-common-consumer-compat-g1；O 控制 /tmp/elfin-occ-compat-o-control。9cc59da1 是 O 后续 driver 修复，不替代 cbdd5364 已评分产品身份。

## 建议的收敛方式

不新增验收项、不先花预算重跑184。先用现有数据直接解决两项业务疑问：G known-free 沿点云→体素→surface→消费者逐层查明；候选碰撞用坐标/高度/半开格/描述符与独立小参考核对，判断 oracle、适配或产品责任。这里的诊断可以先于总判官完工开展，结论不能提前签总验收。

工具工作收缩到一条正式路径：schema/内容身份→逐 case 业务事实→结构化问题集→门→报告。汇总不重新创造 PASS；全局问题单列且阻断，局部替代只能替代指定问题。离线健康/违例/缺证控制必须分别产出可区分结果。已核验且未改动部分复用，不每轮全审。

先得到可信逐 ID 加全局缺口清单，再定最小补采；不预定只剩四个单元，也不默认全矩阵重跑。现有多代合并若继续消耗更多成本，应在工具预演稳定后显式比较一次统一冻结采集与继续合并的成本，再决定，不能自动启动。

共同集成、默认后端选择与性能优化分开决策。可先做只读集成差异盘点，但不能将当前候选宣称验收完成或生产可用。O 可作为后续默认后端的候选，尚不能依据撤回的 run793 比值认定其更快。

## Pointers

- docs/agents/reviews/2026-11-08_0033_occ-g3c-readiness-review.md
- docs/agents/reviews/2026-11-07_1622_occ-g3-full-requirement-audit.md
- docs/agents/reviews/2026-11-04_2132_occ-next-plan-status.md
- /tmp/elfin-occ-structure-optimize/docs/status/evidence/occ_structure_optimize_20261102/perf_lock_affinity/CLOSEOUT.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/K01_KNOWN_FREE_ATTRIBUTION.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/REJUDGE_INVENTORY.json

## Historical provenance

Imported from `docs/agents/reviews/2026-11-08_occ-convergence-summary.md`; original SHA-256 `4adfbab8b4550b0b63470bf4be90ca5a97ac0d01344b0df20069777fb94f8246`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `model`: unknown. Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.
- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
