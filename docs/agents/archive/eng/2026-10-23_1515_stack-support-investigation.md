# 2026-10-23 -- 为什么未叠放：只读调查

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

已有叠放枚举。第六箱失败地图revision6：420格occupied/height0.25/confidencegeometry，750unknown，30free。不是箱顶全部未提交。TypedDriverAdapter.compute_placement将Attachment保守尺寸写进box_wdh；solver以同一尺寸计算支撑窗口。peak>0且任一unknown，先于min_support_ratio0.6拒绝。

## Verification

对冻结失败地图滑窗只做支撑隔离：预览名义WD约0.512/0.333，两个朝向11x7/7x11格，完全已知抬高窗口2+8个；仅WD乘1.1变12x8/8x12格，完全已知抬高窗口0+0，最多箱顶接触比0.875。未执行hull/IK/路径，未捕获实际保守请求，不能当作精确在线重放或声称名义尺寸必能叠放。

## Result

代码复用了保守避碰占地做支撑观测范围，支撑窗口伸到箱顶边缘外unknown导致叠放拒绝，是当前观测支持的阻断机制。不要通过关掉unknown门直接修复；后续设计须显式区分碰撞联合外包与有保证的物理接触/支撑区域，保持Attachment来源可追溯。未修改代码或重跑仿真。

## Pointers

- docs/status/evidence/occ_owner_b1/pack_to_stop_20261023/stack_support_audit.json
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/typed_driver_adapter.py:518
- /tmp/elfin-master-pack-baseline-g3/src/luggage_packing/luggage_packing/placement_solver.py:789
