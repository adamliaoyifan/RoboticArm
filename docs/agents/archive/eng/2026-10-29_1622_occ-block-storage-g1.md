# 2026-10-29 -- 本帧块目录与连续 CellBlock

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-BLOCK-STORAGE
- base_revision: d0d3913949ccc966f680e24b58ecfbbcf6599b51
- started_at: 2026-10-29T14:54:20+08:00
- completed_at: 2026-10-29T16:22:00+08:00

## Summary

A (`8e691a22`) 用本帧块目录替换临时红黑树。B (`7007b352`) 把 CellBlock 改成 512 槽和 known 位图。28 对窗口全部可比较且查询摘要一致。目录对 integrate 影响小；连续块把 BlockBatch 中位降到约 5–8 ms，首个 Surface 中位降到约 14 ms。之后 Fusion 的中位份额在 ApplyBatch。产品验收未评估。

## Requirement

- 只改 observer 包。A 只改本帧定位，B 再改连续存储及查询/恢复。
- 复用 FusionProfileChecks 与 FusionBenchmarkSuite。基线→A 与 A→B 各 12 对 Off，B Off/Stages 4 对。
- 树摘要与 ROI/Surface 摘要必须一致。不改 OctoMap 写算法，不加产品门，不自动上线。

## Changed

- `src/uld_occ_observer/include/uld_occ_observer/block_storage.hpp`
- `src/uld_occ_observer/src/block_storage.cpp`
- `src/uld_occ_observer/include/uld_occ_observer/snapshot.hpp`
- `src/uld_occ_observer/src/snapshot.cpp`
- `src/uld_occ_observer/src/observer.cpp`
- `src/uld_occ_observer/test/block_storage_checks.cpp`
- `src/uld_occ_observer/test/benchmark/fusion_benchmark.py`

## Verification

- 冻结 B 的 CTest 4/4，相关 pytest 21 passed。
- ASan+UBSan 的 `observer_profile_checks` 与 `observer_keyset_checks` 退出码 0。
- Release `observer_node` 在 `/tmp/occ-block-ros` 链接成功，未启动 ROS。
- 28 对窗口 `content_compared: true`，无 mismatch。测量墙钟 2980.6 s。

## Result

- pass at `7007b352c09608df210291273d2b80b468ec7ddd`.
- 本矩阵里 B 更快且摘要一致。这不是产品验收，也不自动替换线上版本。

## Pointers

- `docs/plans/OCC_BLOCK_STORAGE_G1_20261029.md`
- `docs/agents/discuss/2026-10-29_1447_occ-block-storage-g1.md`
- `docs/status/evidence/occ_owner_b1/occ_block_storage_20261029/run01/FINAL_REPORT.md`
- `8e691a2205f1b15702ee096522b90b88b04286f8`
- `7007b352c09608df210291273d2b80b468ec7ddd`
