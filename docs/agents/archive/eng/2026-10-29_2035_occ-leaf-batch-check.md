# 2026-10-29 -- 叶子距离批量化对照 6f759022

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

叶子包围盒下界已改回逐点 einsum。体素距离仍按 8 点一组计算，并记录多叶子缓存的峰值和未使用距离数。对照 `6f759022` 的字段、`lower_bound`、float64 位模式，以及推进假时钟下的超时边界，距离测试 20 项通过。固定 256 点上旧实现墙钟/CPU 中位 57.42 ms，新实现 57.10 ms。缓存峰值 24 片叶子、37248 字节；算出 110376 个距离，用了 65897 个，44479 个未使用。b0/b20 代表组仍 fail，distance 成功子集 P95 为 77.8 / 69.2 ms。50 ms 门未改，全矩阵未跑。批量化改动尚未提交；`6f759022` 仍只代表 fastpath。

## Pointers

- `6f75902202081ee59077faac62289400adfb627d`
- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/luggage_perception/cargo_distance_query.py`
- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/test/test_cargo_distance_query.py`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_leaf_batch_20261029/pairing.json`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/leafbatch_rep_c1_b0/judge_v2.json`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/leafbatch_rep_c1_b20/judge_v2.json`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
