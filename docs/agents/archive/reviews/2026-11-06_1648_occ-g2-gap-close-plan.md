# 2026-11-06 -- G2最小补测与证据复用计划

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户要求按现状优化计划，已形成G2提案：A0离线先行，R03双侧/R12-O驱动集中准备，R05有界诊断并保留历史失败；统一冻结后优先4个目标case，按依赖hash决定是否复用V1，不盲跑全套。现有A0清单多包相对路径可能覆盖，须在原哈希核验范围内处理，旧工件无法恢复不倒签。

R05历史失败不能用后来通过抹去，但不可恢复窗口也不应无限阻塞当前候选的有限验证。计划显式区分旧run与新generation组合证据。本提案未提交冻结/派发，未改变G1 blocked状态，无产品或工具修改、新测试或性能计分。

## Verification

读取G1合同及当前freeze/CLI/V2入口；确认现工具以整matrix运行，按case选择与证据复用映射是待实现项。核对A0实际字节与历史加载证明的区别，避免现在hash背书过去状态。

## Pointers

- docs/plans/OCC_GRID_COMPAT_G2_CLOSE_GAPS_20261106.md
- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/freeze.py
