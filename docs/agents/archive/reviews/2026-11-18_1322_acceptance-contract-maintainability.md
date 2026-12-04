# 2026-11-18 -- 验收约束与维护成本复盘

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

gen2 正确按冻结计划停止；三箱仍为 not_evaluated。维护成本的共同机制是
检查对象、当前消费者和退出条件脱节，并非所有 contracts 都失效。
本次只修订现有 validation 规范，保留原始结果，不新增检查器、skill 或验收层级。

## Observations

审查基线为 `642cae7a0cff3946bb36aef55e647499b66ac987` 加共享工作树现有
dirty 内容；本次未把这些内容归入自己的改动。

| 案例 | 直接证据和机制 | 最小预防及其界限 |
|---|---|---|
| 退役 IDL/ROS1 源码仍被 F19/F24 指向 | repair 报告和官方 CLI 正反例证明治理引用失配；81840996 修复后 gen2 CP2 394/394、baseline 50/50 | 退役时原子更新当前清单与测试；保留历史证据但不把旧路径当当前依赖。不能由此删除坐标或碰撞不变量 |
| PF-A1 旧结构检查 | SOURCE_AUDIT_PROVENANCE 记录已清理的过时源码断言 | 内部命名/布局变化不应要求保留旧实现；公共安装入口仍可有路径契约。行为测试不能被文本扫描替代 |
| 启动预演一次即终止 | gen1/2 计划写死 rehearsal=1；既有 sim-lifecycle 已规定计分前按墙钟限制。gen2 startup manifest 明确 start_authorized=false、three_box=false | 计划制定者 Codex 错把稀缺产品次数预算套给环境预演。后续计划引用既有预演规则，保留每次失败；不能抹去启动失败率或重试产品失败 |
| hardware_pick / migration 历史债务 | gen2 CP4 分开记录缺失 executor 和 pending 27；没有当前硬件或全局迁移通过证据 | 根据当前消费者区分 scoped 判定与全局资格；不把债务标绿，也不让无依赖关系的历史项否决限定范围结果 |

## Evidence boundary

`startup01/launch.log:113` 记录插件已连接参数服务；日志没有 `Received URDF`。
`startup/controller_manager/result.json` 给出服务不可用和 45.000174 秒等待；
manifest 给出 capture_complete=true、residuals_after=[]、outcome=INCOMPLETE。
这些直接支持“controller manager 就绪未达成，症状符合既有 URDF 请求停滞记录”。
既有 sim-lifecycle 同时说明更底层的 transport/executor 原因未隔离、原始旧 dump
已移除。没有受控对照能据此确定“非重构回归”或将历史 1/20 当作本轮故障率。
原始 CP5 报告保留；本复盘对其因果归属作上述限定，不改写原验收数据。

## Decisions

- 保留能描述当前输入、输出、坐标、所有权和拒绝行为的边界契约；
  清理只维护旧目录、旧函数名或无消费者兼容路径的约束时逐项检查消费者。
- 检查的职责与产品代码一致：由最近的模块/边界文档定义一次，其他入口引用。
  本次在已被 agent 索引和回归 skill 引用的 validation.md 落规则，不复制到多个入口。
- 后续流程可读性改进优先维护已有调用路线文档，指出生产入口、数据流、状态 owner
  与失败出口；只有实际跨所有者耦合需要拆边界，不以文件长度或属性数决定拆分。
- 临时 workaround 应在原位置说明所依赖的当前消费者及移除条件；条件消失时连同
  兼容测试一起审查，不默认叠加下一层 fallback。本次未证明任何新的运行代码可删。
- 这些是可审查的规范和计划修正，尚无自动化阻止所有计划再次写错预算。
  已有 CLI 负例回归只证明能发现相应治理引用问题，不能证明项目整体可维护性改善。

## Verification

本轮仅规范和复盘文档变更。执行前后的全局 agent contract 检查均通过；
本次修改的空白及本地链接检查通过。全工作树 diff --check 仍报告其他 agent
已修改的 gen1/gen2 discuss 文件末尾空行，本轮未修改这些文件。
检查日志及输入哈希存放在下方 evidence 路径；没有启动仿真、修改运行策略、
派发 gen3 或消耗产品样本。当前全链路结论继续是 fail / incomplete。

## Pointers

- `docs/architecture/validation.md`
- `.agents/skills/elfin-regression-closure/SKILL.md`
- `.cursor/rules/sim-lifecycle.mdc`
- `docs/status/reviews/SOURCE_AUDIT_PROVENANCE_20261117.md`
- `docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`
- `docs/plans/POST_REFACTOR_ACCEPTANCE_G2_20261118.md`
- `docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt02/CP5_RESULT.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt02/startup01/manifest.json`
- `docs/status/evidence/acceptance_gate_review/20261118/`
