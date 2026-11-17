# 2026-10-23 -- 1cm地图与布局cost完整计划交付

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

按用户要求仅生成完整实施计划，commit fc7c704b，base accc0f40；OCC与高程图默认1cm同源可配置，继续按冻结保守包络选位及支撑检查，新增布局cost，明确统一写接口/所有权/权限。产品未改、未运行仿真。

## Decisions captured

启动参数resolution为唯一配置，运行期只读；map写入复用OccupancyMapStore.apply_update，Attachment唯一包络生产者，cost只读请求内预测patch，ranker唯一候选排序出口。现有MapSnapshot具备原子surface+ledger，新增GetPlacementSceneV2只读导出；扩展ComputePlacementV2传输完整几何/身份/cost，名义与保守尺寸分开字段。2cm同层规划间隙沿用此前讨论，口径明确为候选保守轮廓至已提交测量轮廓；包络尺寸不改。未知支撑硬门不放松，真实地图只提交测量验证几何。

## Verification

只读检查实际文件/接口/单写store/旧排序截断位置，计划262行，主workspace副本sha256一致。完整计划含修改表、新接口字段、纯算法合同、cost公式与唯一排序、S1-S4 owner/依赖、行为及性能门、rehearsal和冻结单场验证、最低样本/失败证据矩阵与资源预算。dispatch_ready=no；计划准备不构成实施任务已派发。

## Result

计划交付完成于fc7c704b。新CLI/接口/测试明确标为拟新增，未宣称已实现或已通过验证。

## Pointers

- docs/plans/PLACEMENT_GRID_LAYOUT_COST_20261023.md
- /tmp/elfin-master-pack-baseline-g3/docs/plans/PLACEMENT_GRID_LAYOUT_COST_20261023.md
