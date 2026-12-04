# 2026-10-29 -- 未变代与未变对象不再重复处理

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

未变发布指针按生产者、路径和摘要复用已校验的 manifest；resync 和新进程会重新哈希正文。载荷只在字节相同时复用已算过的 sha256。固定输入上，空闲阶段 184 次 poll 的正文读取是 0，哈希字节从 87.3 MB 降到 62.5 MB，distance 墙钟中位从 156 ms 降到 57 ms，线程 CPU 仍约 57 ms。代表组 b0/b20 仍 fail：distance P95 65.7/69.7 ms，b0 漏发 3，传播 P95 1041/1003 ms。未改距离算法，未改持久化，未进全矩阵。

## Pointers

- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/luggage_perception/cargo_query_replica.py`
- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/luggage_perception/cargo_query_export.py`
- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/test/test_publish_fastpath.py`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_distance_io_20261029/summary.json`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/fastpath_rep_c1_b0/judge_v2.json`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/fastpath_rep_c1_b20/judge_v2.json`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
