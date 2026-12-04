# 重复访问优化调研

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

保留全部射线和端点时，重复成本来自每格的 `domain.active` 加 `KeySet::insert`。1 cm 域上优先用帧内位图记住已经分类的格，命中端点仍从 free 集合剔除后再更新概率。`discretize`、丢点和 5 cm 分辨率都会改变地图，不作为这个优化。同层箱间距 `SAME_LAYER_CLEARANCE_M` 是 0.05 m，和占据网格分辨率是两个参数。

## Pointers

- /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/occupancy_grid.cpp
- docs/agents/eng/2026-10-28_0100_occ-keyset-cause-review.md
- src/luggage_packing/luggage_packing/placement_solver.py
