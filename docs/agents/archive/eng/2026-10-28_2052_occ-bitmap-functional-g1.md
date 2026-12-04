# 帧内位图去重实现与功能回归

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

在现有worktree从bef80d81实现OccupancyGrid帧内两位分类缓存和唯一free列表，occupied仍全端点准入/hit优先。DDA、线程、端点数量不变。成功扫描才能apply；下一帧清空，包括失败后的复用。添加容量拒绝/形状切换/失败恢复/完整概率树对照。

产品提交d49b49bf；Release CTest4/4，CLI/profile/report13/13，ASan+UBSan focused检查通过。新增1cm/5cm共20帧对旧set参考完整集合、计数、概率树序列化零差异。无仿真或正式性能测量；性能与产品验收保持未完成。

## Pointers

- docs/plans/OCC_BITMAP_FUNCTIONAL_G1_20261028.md
- docs/agents/discuss/2026-10-28_2052_occ-bitmap-functional-g1.md
- docs/status/evidence/occ_owner_b1/occ_bitmap_functional_20261028/run01/REPORT.md
- /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/occupancy_grid.cpp
