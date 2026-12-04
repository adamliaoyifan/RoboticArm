# 2026-10-28 -- Bitmap occupancy latency at 1/2/5 cm

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`d49b49bf` 按 closeout 协议测完 1 cm、2 cm、5 cm。1 cm 的 30k integrate P95 仍是 764–805 ms，预热战役 fail；100k P95 1126–1240 ms 过门，冷启动首次 Surface P95 66–96 ms 过门。2 cm 与 5 cm 的预热窗和冷启动都过门。

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_bitmap_perf_20261028/run01/REPORT.md`
- `d49b49bfbae247d6e69246c2b7d6e79eb39be0a0`
