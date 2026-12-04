# 2026-10-31 -- b51d0bd1 默认关闭合并评估

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

评估 Q-20261031-23 / b51d0bd1：**认可默认关闭状态下合并留存，不批准默认开启，不判完整产品验收通过。** 不再要求重跑离线大矩阵或扩展优化。此为代码评审意见，未执行 merge；实际合并目标与共享工作区存在其他在途改动，应在合并落点核对冲突及默认配置。

边界：`region_fast_path=False`、`placement_budget_s=0.0` 保持；不在 launch/profile 中旁路开启，不把 floor_prior 的区域启发式写成新的全局占用事实。默认关闭时节点在 `_region_fast_path` 入口直接返回，区域语义残项不进入查询；原 solver 精查仍为最终权威。此范围比“区域功能已上线验收”窄。

## Verification

- 审查干净 worktree `/tmp/elfin-placement-regions`，HEAD=b51d0bd1e4088a78546f5c62f79eaee9424184c7。
- 复跑 regions + solver 相关测试：**39 passed in 0.14s**；全包 150+81 为作者报告，本次没有重复全包。
- 原始 2×2 桥接复现：旧实现一个区域跨度 0.10；新实现两个区域跨度 0.05/0.00，显式 union 跨度检查有效。
- 40cm 全 unknown 的拒绝分支、真实高度界保留、weakref 回收及 revision 回落重建测试通过。
- 跑器冷构建与暖命中分离，真实命中断言成立；核路径命名和未包含节点校验器/atlas/传输的限制已明确。原始 JSON 18×30 样本的零假接受/零 success_flip 仅适用于已测输入，不作任意输入保证。

## Remaining limits before enabling

1. **桥接回归用例覆盖不完整。** 新增 7×5 条带测试在旧实现也通过（它是顺序坡阶，没有触发两个既有分量在桥格相遇）。代码修复已由 reviews 原始 2×2 用例确认；建议把该原始用例加入正式测试，防止以后退回原缺陷。这是小型测试补强，不需要矩阵复跑。
2. **floor_prior 修复仅关闭了明显抬高误标，没有实现初始来源识别。** 仍以全 unknown + abs(height)≤0.06 判 prior，未查初始状态；与 solver 默认 support_tol=0.05 也不完全一致。rev=9、height=0.055 仍被区域层标 prior，solver 原门保留。开启前应明确 prior 来源和共同容差，不能称“任意非初始 unknown 均不会被误标”。本次允许关闭合并，是因为区域只作候选提示且默认路径不执行它，并非撤销此语义要求。
3. **489.5ms 是暖缓存离线核路径 P95。** 跑器先冷构建30次、暖读取30次，随后所有计时查询继续同一 identity；虽然计时代码包含 get_or_build，该路径实际不发生冷构建。冷构建时间单列，不能将两项独立分位数相加得出冷请求 P95。完整冷请求、节点校验器/atlas/传输、OCC 更新流资源占用留到开启前的有限集成合同。
4. **生命周期证明有范围。** weakref 证实单快照换版后可释放，revision 5→0 确实触发重建；不能覆盖漏掉 RESET 事件后 identity 重用、在线长会话或全服务内存生命周期。没有发现需要因此阻止关闭合并的泄漏证据，也不宣布全服务无泄漏。
5. 跑器打印 PASS 仍以 over_500ms 而非 P95 判断，也未将 CPU 门纳入判官；现轮两种时间规则均过，无数值争议。集成合同复用该跑器前应统一判官与合同，不把该项变成新的性能实验。

## Pointers

- `docs/agents/discuss/2026-10-31_2051_occ-placement-regions.md`
- `docs/agents/discuss/2026-10-31_1938_occ-placement-regions-draft-review.md`
- `docs/agents/reviews/2026-10-31_2040_placement-regions-result-review.md`
- `docs/status/evidence/occ_owner_b1/placement_regions_review_20261031/review_b51d0bd1.json`
- `docs/status/evidence/occ_owner_b1/placement_regions_20261031/regions_acceptance.json`
- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
