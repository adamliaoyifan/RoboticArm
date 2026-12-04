# 2026-11-27 -- 分阶段不确定性与候选漏斗方案评审

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

采纳方向：区分观测静态几何、携带相对姿态/运动误差、释放落稳过程；
统一几何所有权，廉价确证拒绝前置，原生全臂与整链认证保留。
本次仅源码和方法评审，无参数修改、运行实验或风险保证声明。

事实修正：attachment_geometry.yaml的10%尺寸增长、5度吸附轴yaw和5mm
away-from-contact误差明确是diagnostic bounds/no statistical coverage claim，
没有从轨迹跟踪标定产生控制误差管道。payload_envelope在box/contact轴不
平行时双侧增长高度及away误差；其parallel门为1e-9数值判据。竖直扩张需
逐输入分解尺寸、方位投影、中心偏移、接触轴分支，不能直接归因控制误差。
各轴全尺寸差不能直接当同一世界方向的单侧间隙，两物体不同残余误差相加
不自动等于重复计入。已观测落稳后沿用旧运动界的阶段语义才是主要审计点。

接触是相对支撑面的条件约束：确认稳定接触后法向相对位移可收窄，但支撑
高度/倾斜、箱高、柔顺、回弹/滑移仍有误差。释放间隙阶段尚未接触，不能
提前置零Z；必须区分释放、下落、稳定支持、退离，指定支持接触不能变成
对任意障碍允许穿透。既有顶部覆盖不够证明完整静态边界。

Atlas只提供空场运动学先验与种子，不消除实际箱/工具/姿态/入口/新障碍的
在线精确IK、连接与全臂验证；既有资料已有Atlas-negative后在线局部成功
反例。未知不硬拒。有限搜索超时、NO_IK和单路碰撞不能学成全位置禁区；
仅精确几何重叠等已证拒绝按当前输入/场景身份复用。

机会约束长期可用，近期先明确误差来源与适用阶段。一般形式：若不确定集U
覆盖概率至少1-delta且约束对U内所有误差成立，则可推对应chance bound。
风险分配总和需≤delta，覆盖接触对/时段/上下尾，非仅按轴或d随意均分；
联合界不需独立性，但不保证紧，经验分位数不自动保证未见尾部覆盖。
标定不足时保留保守界；几何离散化误差及数值误差也需独立说明。
不把当前安全参数直接替换成未校准分位数，不让优化器在线自减裕度。

实施建议次序：误差来源/参考系/作用阶段账本与逐项消融控制；放后静态模型
证据化更新；相同场景负例预筛+有作用域的失败回传；认证后布局排序和从
第一箱开始的整序列验证。训练仅排序且不改变门谓词，时延各层实测后定。
当前单件到达接口不隐式变成缓冲箱重排；容量优先目标不在讨论中替换成
未经未来分布定义的期望体积/严格节拍目标。

## Pointers

- `src/luggage_planning/config/attachment_geometry.yaml`
- `src/luggage_description/luggage_description/payload_geometry/payload_envelope.py`
- `src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py`
- `src/luggage_planning/luggage_planning/joint_operation/atlas.py`
- `docs/status/evidence/placement_feasibility/20261127/REPORT.md`
- `docs/agents/eng/2026-11-27_1519_map-update-ownership.md`
- Contact mechanics: https://underactuated.mit.edu/multibody.html
- Risk allocation: https://groups.csail.mit.edu/mers/publication_uploads/Publications/2013/ono_williams_blackmore/ppcdsubr.pdf
