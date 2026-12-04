# 2026-11-27 -- 放后静态障碍更新的最小职责边界

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户讨论：携带期用保守包络，静止后依据传感器更新，如何避免复杂边界。
源码确认runtime在状态机COMPLETE后执行finalize_world、adopt_observed_release；
既有放后边界可容纳该能力，无需在正在执行的撤离腿中切换模型。
地图已有传感器融合；缺的是保留碰撞模型的证据化更新。observed_target明确
只验证顶部覆盖，不证明物体身份或完整静态几何，不可直接当缩包络许可。

设计建议（未实施）：观测所有者产出关联到旧箱的静态障碍及剩余测量误差、
观测身份；规划侧在下一次prepare场景构建边界选择已验证静态模型，否则
保留原保守模型。一箱一个有效刚体表示，旧/新不能永久并存；传感器占据和
unknown继续按现行规则使用，不能因替换刚体而清图或删除其他物体。
使用既有场景版本/快照绑定，完整构建并验证新场景再供下一次规划使用；
不要求传感器停止更新，也不建立跨地图/MoveIt的双写分布式事务。
持有旧版本证书的计划仍遵守既有新图重新认证规则。

最小边界控制：新鲜且身份明确的静态观测替换成功；顶部局部可见不能单凭
覆盖率缩界；关联不明/旧帧保持旧界；构建/提交失败旧场景仍有效；重复更新
无重复物体；其他障碍和未知格不被删除；静态尺寸/位姿误差仍受约束。
证据不足沿用保守模型并记录，后续无解不谎报满舱、不自动追加观测动作。
只提出职责设计，不声称现有观测已足够建立静态模型或容量将增加。

## Pointers

- `src/luggage_planning/luggage_planning/joint_operation/runtime.py`
- `src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py`
- `docs/agents/eng/2026-11-27_1444_envelope-placement-coupling.md`
