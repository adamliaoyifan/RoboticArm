# 2026-10-29 -- distance 退化与 io 区间拆分

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

同一快照、同一 256 点、同一 66445 个 examined cell 上，distance 线程 CPU 中位约 62–65 ms，墙钟中位在 poller 稳态空转时是 156 ms。多出来的时间这条查询线程不在 CPU 上。注册表锁等待最大 0.002 ms。撞上 wall≥100 ms 的 poll 只有 1 次，不足以把退化记成单次大 apply。`_nearest` 没有批量化。

发布 `io_ms` 中位 593 ms 里，载荷 sha256 中位 373 ms（约 87 MB）。对象 write/flush/replace 合计约 48 ms。`fsync` 与 `fdatasync` 都是 0。持久化方式没有改。未换绑，未跑全矩阵。

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_distance_io_20261029/summary.json`
- `docs/status/evidence/occ_owner_b1/occ_query_g4b_gen3_20261028/representative_5a048e8d/diag_distance_io_20261029/diag.py`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
