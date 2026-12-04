# 2026-10-30 -- lexsort 叶子排列没有明确收益

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

距离查询的方块内叶子排列从 stable `argsort` 换成 `lexsort` 前缀后，固定输入 30 对无探针配对的线程 CPU 降幅中位是 0.140 ms，字段 0 差异。收益门是 5.0 ms，没有达到。探针补丁和桶边界已落盘，逐样本未归属时间中位是 8.171 ms。工作树查询源已回到改动前的叶子批量化文件。代表组未跑。

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_leaf_batch_20261029/cpu_split_reading.md`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_leaf_batch_20261029/lexsort_pair.json`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
- `6f75902202081ee59077faac62289400adfb627d`
