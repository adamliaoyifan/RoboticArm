# 2026-11-07 -- G2 完整采集前边界确认

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

核对 c65cf6b1 的 SUPPLEMENT_MATRIX 与 MERGED_VERDICT：整体 NOT-ALL-PASS，完整采集未启动，方向符合0915。此次是计划和状态口径核对，未重跑自测或独立复核全部 typed 断言实现。

剩余工作按现有矩阵 #1–#4 执行，无新增验收范围。但顺序 join 与独立 oracle 尚未闭合，因此 A2–A4 的现有 PASS 只能表述为已实现检查通过，不能等同完整冻结业务验收通过；正式验收状态需体现 F07 的未评项。

## Acceptance

完整采集前的停止线沿0915：

1. 四类输入所有实际变体具备冻结摘要、归档字节及运行实例加载证明。
2. R03/R05/R12 的身份/请求/阶段关联和顺序判定，以及全候选对地图/策略的独立 oracle，须先实现并通过离线控制及必要短链预演。矩阵“顺序 join 列入采集后核验”应解释为采集后执行已冻结的核验器，而非采集后才开发规则。
3. 离线控制至少覆盖原清单中的缺载荷、错身份关联、颠倒关键顺序、非法候选仍贴 PASS 标签、缺/超 deadline；对应健康控制通过。仅有 w14/w15 最小反例翻拒不代替这些既有要求。
4. 预演先证明新字段实际产生且可独立重算，再冻结工具/产品/输入，执行一次184 ID采集。当前历史缺口不倒填、不回写旧判定。若缺载荷就 NE，不为了清绿改变业务期望。

不需要另起一轮产品性能/长稳测试。现在可以继续完成矩阵 #1–#4 的实现和预演；尚不能将此次状态汇报当作完整采集已就绪的验收。

## Pointers

- docs/agents/reviews/2026-11-07_0915_occ-g2-supplement-readiness.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/SUPPLEMENT_MATRIX.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/MERGED_VERDICT.json
