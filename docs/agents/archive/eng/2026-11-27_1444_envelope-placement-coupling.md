# 2026-11-27 -- 保守包络与放置策略耦合复核

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

只读源码复核，复用既有归档实验，无新产品修改或原生/live调用。
名义placement枚举与落稳支撑检查使用实测尺寸；绑定抓取后的frontier/EMS
候选使用真实释放包络收缩可选中心域，并额外消费现行地图margin。绑定准入
再次验证同一包络，不是把已膨胀尺寸重新送入包络构造器。重复检查本身不
叠加距离；独立名义hull门与包络hull门取条件交集，也不应直接相加余量。

原生全臂碰撞同时消费当前持箱保守包络与旧箱保守世界模型。
scenes.py在retreat世界中使用保守尺寸；runtime_ports.finalize_world深拷贝
该对象，仅换joint-operation-placed计划身份。adopt_observed_release核验观测
并返回快照，没有替换旧保守模型。这是两物体误差边界相叠，不是已证实的
同一包络二次膨胀实现错误。移动/抓取不确定性在落稳后是否仍适用，以及
何种独立观测足以产生新的静态边界，须专门资格化。

排序的剩余矩形/开口面积/邻边距离主要用名义足迹和观测surface；认证分数
又将释放包络与固定hull边界格交叠数插到面积/间隙之前。因此包络通过候选
收缩、原生双侧碰撞和边界风险排序共同影响选点，不能归结为安全余量一种。
既有证据：单独换入新箱释放包络使计划XY间隙减少5.43–9.92cm；这是描述性
几何对照，非总代价分解。seed2第4箱63目标保守载箱与保留旧箱模型全交叠，
名义载箱与同一旧箱模型0交叠；不等于实物碰撞或允许削减包络。

建议将放后模型生命周期审计提升至排序调优之前/并行：当前搬运包络、释放
预测边界、经观测确认的静态障碍分别明确误差来源和失效条件。不能仅凭
释放成功或顶部可见就换成裸名义箱；只有身份、位姿、尺寸及误差边界足够
时原子替换，证据不足保留旧界。地图和原生世界保持一致的消费解释。
不新增按箱号硬编码、不清unknown、不直接减现行10%/5度/地图margin。

## Pointers

- `src/luggage_packing/luggage_packing/placement_query.py`
- `src/luggage_packing/luggage_packing/selected_pose_admission.py`
- `src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/scenes.py`
- `src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py`
- `docs/status/evidence/early_placement_review/20261127/REPORT.md`
- `docs/status/evidence/placement_feasibility/20261127/REPORT.md`
- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/GAP_ATTRIBUTION.md`
