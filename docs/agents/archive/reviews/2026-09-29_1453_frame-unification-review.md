# 2026-09-29 -- Frame unification review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

复核用户提供的 `frame_conventions_audit.md`，建议容器内任务几何以
`container_link` 为唯一规范表示，但不把整套机器人系统强行压成一个帧。
本次是设计复核，未修改运行代码、既有审计或规范，未派发实施任务。
依据为 HEAD `c07fe95c6fb26c09ef339ee4ebe6f5e574a8048f` 加当前共享工作树；
检查时已有 88 项 dirty/untracked 路径，不能把发现归因于纯 HEAD。

## Findings

- **已由源码确认：** `SlotSpec.place_pose` 无帧字段；planner 输出 base_link，
  mapper/scene_manager 的 AddPlacedBox 输入解释为 world。属于接口歧义；不能由此
  声称所有现有调用已错位。`place_only_eval_driver._slot_world_msg` 存在显式转换，
  fixture 安装也明确创建 world SlotSpec。
- **已由源码确认：** planner `_annotate_frames` 将候选 yaw 直接写为 yaw_world，
  未加容器 yaw；builder `_construct_base_pose` 的位置是容器到 base 转换，姿态
  却直接按 base yaw 生成，metadata 仅声明 grid.frame=container_link。位置与姿态
  的参考帧必须分别核实，不能凭 grid.frame 推断整份 atlas 的语义。
- **审计需修正：** π 对称不能掩盖非正方形箱子的 π/2 帧差。几何 yaw 的周期是 π，
  不是 π/2；正方形足印才有额外的 π/2 对称。
- **审计需修正：** `[0,1,0,0]` 与 `[0,-1,0,0]` 是 q 与 -q，表示同一 SO(3)
  旋转。现有 waypoint_generator 注释声称二者相差 180° 是错误的几何解释。
  关节绕转/IK seed 可以影响路径，但四元数符号本身不是关节分支。
- **影响尚未证实：** 漏掉 deploy 的 π 必然使 nearest_box_yaw 选错腕分支。
  五组非平局 reference 下，target=-π/2 与 +π/2 产生完全相同的选择。
  这只反驳“必然”，不证明全部 deploy 调用安全；配置使用 3.1416，非严格 π，
  且有限候选枚举、平局、其他消费者均需单独验证。
- **不能直接接受 Y4 修法：** atlas 保存具体工具姿态对应的 IK、关节余量、
  transit/contact seeds 和连通分支，不能仅凭矩形足印 π 对称就把所有查询折 π。
  tool yaw=0 和 π 确有 π 的姿态差。若设计 π 周期的“箱子可放”聚合查询，必须
  返回实际选中的工具姿态和分支；一条分支失败不能推出另一条也不可达。
- **术语需修正：** “6 个帧”混合了 TF 参考帧与数值表达约定。floor-relative
  height 是标量基准，volume-center-local 是局部坐标约定，不必各新增一个 TF。
  surface map 的局部 frame 标签也不能自动解释嵌套 center_base 的父帧。
- **不能机械删除两个 contact helper：** atlas_contact_point 与 solver_contact_point
  当前服务于不同数据模式；前者依赖 replay peak，后者从 solver 体心坐标恢复 peak。
  应先在适配边界规范化数据，再共享计算，缺字段应报错而非回退 0。
- **其他解释边界：** width 在 footprint API 中定义为沿 yaw 的尺寸，不是通用的
  “必为长边”保证。体素顶面 `(iz+1)*resolution` 是表面高度的合理定义，不能
  未经契约判断就改成中心 `(iz+0.5)*resolution`。未知格数值 0 是否安全取决于
  state/confidence 及 floor-prior 策略；改成绝对 z 不能替代这些约束。

## Recommendation

1. 容器内 hull、地图、槽位、扫掠、候选路径采用 container_link 坐标。
   `world` 用于跨物体场景、可视化和当前 MoveIt 规划；IK 的输入使用求解器要求
   的 base frame；控制器最终消费关节轨迹，不能统称“控制器使用 world”。
2. 对外 SlotSpec 明确带 frame/stamp 的箱中心 pose，规范输出固定 container_link；
   尺寸绑定箱体自身轴。内部禁止无名 local/base 数组跨模块传递。转换完整 position
   与 orientation，并携带场景/标定版本；仅加 frame 字段而无人验证并不能修复问题。
3. 地图表面统一输出 `surface_z_container`，地板为配置导出的 `floor_z_container`。
   派生量 `height_above_floor = surface_z_container - floor_z_container` 可以存在，
   但不作为第二份可独立更新的真值。0.53 是当前配置值，不能变成通用硬编码。
   容器 z 的“绝对”只相对于 container_link 原点，不是 world 高度。
4. 箱体几何角 `box_axis_yaw_container` 按 π 等价；工具用完整 quaternion；
   关节姿态/轨迹保留 seed、分支和关节范围。抓取变换连接箱体与工具，不能默认
   任意抓取下 tool yaw 等于 box yaw。当前中心吸附、水平箱体的半高公式仅是特例。
5. 边界集中使用同一变换模块。一般位姿使用 SE(3) 复合；当前 2.5D 算法明确限制
   水平容器，roll/pitch 超出契约应拒绝。函数支持全 RPY 的点变换并不证明堆叠、
   重力和工具朝下策略支持倾斜容器。
6. atlas 明确 position_frame、orientation_frame、工具朝下参考、yaw 周期和分支语义。
   改 yaw 语义后必须重新认证，不能只改 metadata。world/container 坐标选择本身
   不决定是否可复用：机器人与容器相对位姿、重力/外部障碍、payload、工具及模型
   都可能影响有效性；当前 scene_tf_hash 是文件哈希，并非已实现的相对位姿认证。

实施顺序建议为：先锁定契约与离线几何对照案例；再修实际 frame/pose 边界与 atlas
采样/查询语义并处理旧产物；最后完成 z 数据字段迁移、删除旧适配。迁移用 schema
版本和适配器，双字段须由同一值派生且校验一致。未来验证至少覆盖非正方形尺寸、
容器 yaw=0/π/2/π/非轴对齐值、非零 world 平移和高度、地板与堆叠、q/-q、π 等价
箱体角与不同工具分支；这只是验证方向，不是已批准或可派发的完整验收计划。

## Verification

完成针对性源码检查和七项纯 Python 数学观测（五组 nearest_box_yaw、两组 quaternion
角距离）。未启动 ROS/Gazebo、未验证 IK/硬件、未作成功率或端到端安全结论。

## Pointers

- `docs/architecture/frame_conventions_audit.md`
- `docs/architecture/placement.md`
- `docs/architecture/container_geometry.md`
- `src/luggage_msgs/msg/SlotSpec.msg`
- `src/luggage_packing/scripts/placement_planner_node.py`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `src/luggage_planning/scripts/scene_manager_node.py`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py`
- `src/luggage_planning/scripts/reachability_atlas_builder.py`
- `src/luggage_planning/luggage_planning/atlas_runtime.py`
- `src/luggage_planning/luggage_planning/reachability_atlas.py`
- `src/luggage_planning/luggage_planning/waypoint_generator.py`
- `src/luggage_packing/luggage_packing/placement_reachability.py`
- `src/luggage_perception/luggage_perception/box_geometry.py`
- `docs/status/evidence/frame_unification/2026-09-29_1453_math_review.md`
