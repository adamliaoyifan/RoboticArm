# 2026-10-29 -- distance 固定输入 CPU 分段

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

批量化保持为未提交的负结果，`6f759022` 仍只代表 fastpath。同一张 1 cm、20 箱、33 次积分的图和代表组 256 点上，5 次查询的线程 CPU 中位是 69.5 ms（含分段探针）。四段中位：层级搜索/堆 25.4 ms，距离算术 23.4 ms，几何与成员准备 8.4 ms，结果构造 3.5 ms，未归入探针的 8.7 ms。五次都是搜索大于算术。下一次只动搜索里每个方块的叶子排序和堆游标，不再改距离算术，也不再试批大小。全矩阵未跑。

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_leaf_batch_20261029/cpu_split.json`
- `6f75902202081ee59077faac62289400adfb627d`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
