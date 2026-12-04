# 2026-11-05 -- 新G消费者兼容实施与验证合同

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

按用户优先得到两套可共同集成实现的决定，落盘新G兼容G1执行合同。范围含真实validity、无损epoch、严格启动接纳、reset竞态、恢复robot/map、新旧快照/候选/plan token和共同C1上O回归；不混入性能优化、B1/B2/B3评分或master合入。

源码核对发现G UUID对C整数epoch与旧桥31位截断不兼容；C未seen validity入口放行、generation=0可绕过部分校验、ROS Time属性调用错误、robot零stamp补当前时间均须在本共同链处理。方案采用C内部无损字符串身份、原生wire保留、真实生命周期查询/发布，禁止工具伪造状态。

验证口径：V1每必需consumer 10状态×2后端×2hull；V2每后端12个受控时序；V3原始完整run经正式判官12类变异及健康控制。A0–A5逐门阈值、分母、30s截止、正例、独立完整候选oracle、回归范围、故障dump和重放均已列明。小样本有限行为测试不声明长期可靠性或速度优胜。

## Verification

读取架构索引、perception/placement/real_scenario规范、debug evidence规则、G store/query/node及C placement_admission/node与旧C'；核对确切基线SHA与消息epoch字段。检查40/24样本算术、阶段依赖、证据路径及待实现CLI标识。只写计划与角色记录，未执行产品测试，未启动Claude。方案尚无提交后的plan_revision，dispatch_ready=no；不冒称已冻结派发。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/agents/reviews/2026-11-05_1437_occ-next-todo-and-metrics.md
- docs/plans/OCC_DUAL_BACKEND_CONSUMERS_G3_20261104.md
- a4ac889e9130cc8ab0fa6d81f0060d8b480337af
- cbdd5364206dca70c89c251b43c681c708e0c5cf
