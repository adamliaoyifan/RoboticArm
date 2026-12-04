# 2026-11-01 -- OCC统一接口与比较语义

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户询问unknown初始化差异下如何统一接口比较。本轮仅给设计建议，不开放公平比较或正式评分。当前查到的自研Python LogOddsGrid同样初始unknown；其UNKNOWN还包括已更新但落在双阈值中间的格子，与OctoMap未观测含义不等价。occupied_threshold=0.50/free_threshold=-0.35直接比较log-odds，不是概率0.5。Geometry GT填空方法存在，不能据此推断实际评测启用。

建议统一观测身份、租约/ROI/Surface接口，同时明确observed、分类、log_odds和来源；旧自研状态不能可靠反推出observed，需更新路径维护标记，不能用log_odds!=0替代。后端算法对比需另行统一射线、逐帧去重、hit优先、概率/截断、分辨率和边界及共同分类政策；原生系统对比保留各自语义并报告覆盖率/误空率/放置结果，不能称同语义速度比较。floor_prior只作共同放置政策，不能作为地图free输入。prune保持无损合并，查询展开到共同分辨率，树和读视图资源分别报告。

## Pointers

- `src/luggage_perception/luggage_perception/voxel_log_odds.py`
- `src/luggage_perception/luggage_perception/cargo_volume_mapper.py`
- `docs/architecture/placement.md`
- `/tmp/elfin-occ-octomap-repair-2cm-g1/src/uld_occ_observer/src/occupancy_grid.cpp`
