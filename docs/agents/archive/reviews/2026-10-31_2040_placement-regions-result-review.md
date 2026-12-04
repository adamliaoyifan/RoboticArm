# 2026-10-31 -- 区域功能实施结果审查

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户要求检查 R1–R6 结果。审查实现 98ef88fb；小型复现使用同分支干净 c7ee64b8（相对 98ef88fb 仅新增架构文档）。结论：保留默认关闭；修复下列两处区域语义缺陷后再考虑合并。当前证据不足以批准默认开启或宣布完整产品验收通过。没有改产品、合并、启用、启动仿真或重跑大矩阵；本记录不是新增实施派单。

## Findings

1. **P1：多分量合并违反全局高度跨度。** `placement_regions.py:199–217` 只判断各邻接分量与当前格分别兼容，然后无条件合并邻接分量。2×2 输入 state=`[[unknown,free],[free,free]]`，height=`[[0,0],[0.10,0.05]]`，容差 0.06，实际得到一个跨度 0.10 的区域。单方向 ramp 测试不能覆盖此桥接情形。每次合并必须对合并后 union 的 min/max 重新判门，保留不兼容分量；补桥接行为测试。此缺陷破坏区域不变式，尚未证明绕过原 solver 精查。

2. **P1：全 unknown 无条件变成 floor_prior。** `placement_regions.py:277–289` 不检查是否是初始先验，也不检查高度。已接纳 revision=9、全 unknown、height=0.4 的小图被输出为 source/support=`floor_prior`、z_min=z_max=0。用户允许的初始空舱不等同于后续任意全 unknown 地图；必须使用明确先验来源/生命周期条件，保留未知观测为未知。原 solver 仍查原始高度，因此本复现不声称错误放置已发生。

3. **P1 验收范围：query≤0.5s 尚未由当前计时证实。** `run_regions_acceptance.py:123–135` 预先完成构建和候选生成，计时仅包围无 node validator / atlas hook 的 `solve_placement`；不是请求往返。节点中的区域构建在 solver 预算前，排序、atlas、序列化等也不受枚举 deadline 全程约束。493.860ms 是该离线 solver 的 P95，不能直接冠名完整 query P95。不要以降低枚举预算替代正确的入口到出口计时。若用户最终合同只要求 solver 指标，应明确改名与范围；否则需一次有界、含冷构建及实际门的请求级验证。

4. **P2：warm 验收没有样本。** 跑器偶数样本换新 revision、奇数又换回原 revision；单快照缓存每次都失效。复现 30 builds / 0 hits，原 JSON `warm_hit_ms.median=null`。因此“warm≈0ms”未被该验收测得，应标 not_evaluated；改为同一 identity 冷、暖成对读取并报告真实样本数。缓存单元测试的命中功能证据仍有效。

## Evidence limits

- 原 JSON 18×30 样本确有 false_accept=0、success_flip=0；178 次 budget_exhausted。支持“这些输入上均找到合法解”，不支持“所有有解输入均能在有限预算内找到”。优先候选未覆盖且合法位置位于扫描尾部时，回退也可能耗尽预算；这是有界搜索的覆盖限制，不是再跑许多随机实验就能证明不存在。
- 复用原精查体是正确方向，但 baseline 与 fast 共享同一精查实现，只能证明区域路径的相对一致性；不能独立证明完整场景物理安全。现跑器未接入节点约束回调及 atlas。
- CPU 0.02–0.47 是用单次 CPU 中位数推算 1qps 占比，不是包含 OCC 更新流的持续运行总占用。冷构建占 200ms 比例也不证明实际更新吞吐达到 5Hz。
- 单快照引用结构未见按历史 revision 累积的显式容器，但现有证据没有旧快照释放/反复 RESET 的生命周期验证。不能声明“无内存泄漏已验收”；也没有证据据此认定存在泄漏。RSS 不设硬门不等于取消生命周期正确性。
- 跑器最终 `bad` 用 `over_500ms` 而非 P95，且未将 CPU 门并入判定；应与已拍板聚合规则统一。本轮数据 P95 与 max 均未触发该分歧，不改变已记录数值。

## Bounded next step

建议仅修两处确定缺陷、修计时/冷暖判官，补针对性桥接/非初始 unknown/旧快照释放测试；再按已批准的有限矩阵验证受影响项。请求级验证覆盖初始冷构建、正常更新、RESET 和真实约束调用，不扩展到自适应网格、GC freeze 或新的优化战役。无解率 0 应限定于约定输入集；若要求任意有解输入绝不漏解，必须先处理其与严格有限预算的冲突。

合并与默认开启分开：修复后可评估默认关闭合并；开启需完整计时、资源范围及生命周期证据。产品仍默认关闭，且本审查不替用户确定新的分辨率预算。

## Pointers

- `docs/agents/discuss/2026-10-31_1938_occ-placement-regions-draft-review.md`
- `docs/agents/discuss/2026-10-31_2032_occ-placement-regions.md`（Q-20261031-22 dispatch_ready=no，未领取实施任务）
- `docs/status/evidence/occ_owner_b1/placement_regions_20261031/regions_acceptance.json`
- `docs/status/evidence/occ_owner_b1/placement_regions_review_20261031/reproduce.py`
- `docs/status/evidence/occ_owner_b1/placement_regions_review_20261031/result.json`
- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
- 实现定位：`/tmp/elfin-placement-regions/src/luggage_packing/luggage_packing/placement_regions.py`
- 计时定位：`/tmp/elfin-placement-regions/src/luggage_packing/test/run_regions_acceptance.py`

复现命令：`python3 docs/status/evidence/occ_owner_b1/placement_regions_review_20261031/reproduce.py`。输入、输出、修订及 dirty 状态已保存；仅三项确定性模块检查，无性能评分。
