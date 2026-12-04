# 2026-10-30 -- O5–O7 接口取证

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-INTERFACE-DATA-COLLECTION
- base_revision: 0142027624e5014c997bba0a31c6c14a53a7fdac
- started_at: 2026-10-30T16:08:47+08:00
- completed_at: 2026-10-30T17:10:00+08:00

## Summary

按冻结计划做了 A–E 取证，没有改产品，也没有重跑评分。历史 O6 517.297808 ms 和 O7 的 Surface、过载、恢复失败都保持。

## Requirement

- 只收集接口边界，不修产品，不把本代写成产品 PASS。
- 先自测和预演，再扰动门，然后查询、过载、恢复和 O6 失败组。
- 探针只在独立诊断副本里，冻结产品 install 不动。

## Changed

产品源码未改。工具在 worktree `agent/test/occ-octomap-perf-measure-g1`，提交 `57d8c0bfe23fee54920c89c06a2b6bdcb97de976`。诊断二进制不在该提交里，由 `probe_sha256` 和 `node_sha256` 标识。

## Verification

- `test_interface_events.py`：11 passed。
- 预演事件可连接，footer 丢事件为 0。
- 四臂查询、正常窗、过载窗、六次恢复和 O6 Off/Stages 都跑完。实验进程时间 744 秒，不含等锁。
- 内容哈希在探针开和关之间一致。Acquire 的 P95 比是 1.104，缓存命中的重复 Surface 比是 5.66，但后者两边都不到 0.01 ms。这两项不拿插桩绝对值当性能结论。

## Result

取证交付完成。产品验收不是 pass。证据：`docs/status/evidence/occ_o5_o7_interface_collection_20261030/run01/FINAL_REPORT.md`。

## Pointers

- `docs/agents/discuss/2026-10-30_1553_occ-o5-o7-interface-collection-g1.md`
- `docs/status/evidence/occ_o5_o7_interface_collection_20261030/run01/FINAL_REPORT.md`
