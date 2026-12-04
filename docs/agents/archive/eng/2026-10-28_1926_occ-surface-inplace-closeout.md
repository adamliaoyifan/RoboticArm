# Surface 版本原地收尾

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

在 `/tmp/elfin-occ-octomap-perf-cursor-g1` 的 `927d64a9` 上删除逐格诊断计时，保留调用方持有的 `OccupancyScan`、每帧 `KeyRay`、按块 Surface 和统一诊断接口。domain 首次 `active_count` 扫描与每次块扫描分开记录，首次 Surface 总时间仍包含初始化。

新提交 `bef80d81b373bb0fe057fd6170006c68530fd9fe`。提交后的 Release CTest 通过。与已核对的 `f6fca3e5` 二进制做了 12 个 Off 配对窗和 120 对全新 domain 首查。396 对帧与 120 对首查的概率树和列摘要一致。integrate 回退容限 12/12 通过。产品 integrate 门 12/12 未过，首查 Surface 四组未过。正式 O5/O6/O7 未跑。

## Pointers

- docs/plans/OCC_SURFACE_INPLACE_CLOSEOUT_20261028.md
- docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/FINAL_REPORT.md
- docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/AB_REPORT.md
- docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/COLD_SURFACE_REPORT.md
- docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/TEST_REPORT.md
