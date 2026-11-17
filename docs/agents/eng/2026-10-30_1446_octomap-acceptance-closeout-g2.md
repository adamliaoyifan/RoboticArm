# 2026-10-30 -- OctoMap O6/O7 收口

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-O6-O7-EVALUATION
- base_revision: 4c8f1862ec357cb01616f4b04be636227461cf44
- started_at: 2026-10-30T14:04:29+08:00
- completed_at: 2026-10-30T14:46:00+08:00

## Summary

核平 144 组来源并复算原门。O6 保留 `r01_b00_cuboid_c30000_o50_x50` 的 integrate P95 517.297808 ms。O7 九个正常窗仍因 Surface 失败，过载 77 个 ID 没有回执，恢复查询的第一次 STALE 保留。Surface 诊断不评分。产品验收不是 pass。

## Requirement

- 不改产品、不放宽门、不重跑全矩阵。
- 116 组与 28 组必须互斥且并集为 144。真实失败保留。
- 77 个未完成 ID 逐条留下最后观测，缺证据标 unknown。
- Surface 只区分可观测阶段，不能把残差叫成积分成本。新增诊断最多 90 分钟。

## Changed

产品源码未改。工具在 worktree `agent/test/occ-octomap-perf-measure-g1`：

- `src/uld_occ_observer/test/benchmark/closeout_g2.py`，提交 `4652995cf25a7ff334a8d5f5b395054c4c466b24`
- `src/uld_occ_observer/test/benchmark/surface_diag.py`，最终提交 `0142027624e5014c997bba0a31c6c14a53a7fdac`
- `src/uld_occ_observer/test/test_closeout_g2.py`

## Verification

- `test_closeout_g2.py`：7 passed。覆盖重复或缺失分组、29 样本、第 29 条 P95、错误输入身份、全失败查询、缺完成、重复完成、恢复 STALE、资源 unknown。
- 144 组复算 P95 与历史摘要差为 0。失败组 P95 仍是 517.297808 ms。
- 九个正常窗只因 `surface_ms` 失败。过载 pending 77，完成状态 unknown。恢复查询 1 次 STALE、29 次 OK。
- Surface 四臂完成，墙钟 143 秒，`not_scored`。observer 已退出。

## Result

交付符合收口计划。产品验收保持未通过。证据：`docs/status/evidence/occ_o6_o7_20261029/closeout_g2/FINAL_REPORT.md`。

## Pointers

- `src/uld_occ_observer/test/benchmark/closeout_g2.py`
- `src/uld_occ_observer/test/benchmark/surface_diag.py`
- `src/uld_occ_observer/test/test_closeout_g2.py`
- `docs/status/evidence/occ_o6_o7_20261029/closeout_g2/FINAL_REPORT.md`
