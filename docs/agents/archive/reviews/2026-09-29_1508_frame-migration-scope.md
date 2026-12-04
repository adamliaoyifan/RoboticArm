# 2026-09-29 -- Frame migration scope and omission detection

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

延续 `2026-09-29_1453_frame-unification-review.md`，回答用户的逐功能改动范围与
漏改定位问题。源码检查基于 `c07fe95c6fb26c09ef339ee4ebe6f5e574a8048f` 加共享
dirty tree（检查时 88 项）；包括 Humble 安装入口、关键消息和转换消费者。
这是范围复核，不是已经批准的实施/验收计划，也不宣称覆盖所有运行分支。
本次仅新增此角色记录，未修改代码、规范、接口或既有任务；未启动仿真。

## Findings

新增确认的源码契约缺口：

1. `trajectory_selector_node._select` 按 container/map 帧读取 SlotSpec，
   placement planner 输出同类型却是 base_link，waypoint 节点通过
   `place_slot_frame` 参数解释该类型。没有消息内声明阻止错误拼接。
2. `MotionSegment.target_pose/waypoints`、`SelectPlacePath.start_pose`
   都是无帧裸 Pose。各执行入口需要 frame、目标 link 和数值语义验证。
3. selector `_segments` 通过 map_to_world 转位置，但用 winner yaw 直接构造
   工具四元数；转换回调只有 xyz，无法同步转换姿态。是非零容器 yaw 下的源码
   风险；本次未作运行复现。选择器 service 的集成情况不能从进程内 eval 推断。
4. selector `_select` 把 slot 中心直接作为 target；下游
   `generate_path_variants` 文档要求 suction-frame 点。须明确箱中心到吸附/TCP
   的变换边界，并用真实 service 链验证。不能让测试探针自行填入接触点后掩盖
   SlotSpec 的实际中心契约。此处未度量运行后果。
5. detector 当前将点云变换到 world，DetectedLuggage 与 suction candidates 的
   header 为 world 且保留采集时间。pick 无需迁为 container_link；应强化消费契约。
   candidate 的观测一致性检查不等价于验证该 frame 是执行器期望的 world。
6. waypoint `_pose_to_world` 对空 source_frame 原样放行，并构造无 stamp 的
   PoseStamped；`_slot_in_world` 原地改 request slot。迁移需要拒绝缺帧、区分
   采集时刻与当前机器人状态时刻，并返回新对象，避免重复转换及身份丢失。
7. 前次审计对 mapper “只转位置”的表述需要限制：`_to_container` 保留 orientation，
   但 `_on_add` 和 `_on_remove` 随后显式减掉容器 yaw。不能重复减一次。
   要修的是裸输入契约、散落转换和完整 pose 接口，不应把已存在的 yaw 修正遗漏。

## Module inventory

“改”表示建议修改接口或表示；“加固”表示保留主要数值行为，补边界校验；
“隔离”表示历史路径不应被当作已完成迁移。下表不是已实现状态。

| 模块/动作 | 范围与目标 | 主要源码指针 |
|---|---|---|
| 场景、TF、标定 | 改：集中完整 pose/point/vector 变换；地板与天花配置派生；同一事务绑定标定版本；水平容器约束显式验证。已有正确变换复用 | `src/luggage_description/luggage_description/scene_tf_config_utils.py`; `src/luggage_description/config/scene_tf_deploy.yaml` |
| 接口与适配 | 改：SlotSpec 明确 container 箱中心；MotionSegment 明确 frame 与目标 link；selector start 明确 TCP；消息/纯 Python 适配不丢身份；版本迁移 | `src/luggage_msgs/msg/{SlotSpec,MotionSegment,DetectedLuggage,SuctionCandidate}.msg`; `src/luggage_msgs/srv/{BuildMotionSequence,SelectPlacePath,ComputePlacement,AddPlacedBox,RemovePlacedBox}.srv`; `src/luggage_planning/luggage_planning/{pose,ros_message_adapters}.py` |
| 相机/Livox 入口与预处理 | 加固：保留光学/传感器原生帧；对齐、单位、采集 stamp、deskew 和 TF 缺失拒绝路径；不为统一而修改外参 | `src/luggage_perception/scripts/{sensor_preprocessor_node,d555_transport_adapter_node}.py` |
| 分割与感知定位 | 加固：2D 保留 optical；3D 检测、顶面、法向/吸附点继续 world 并保持同一次观测；PCA 尺寸轴与 yaw 绑定；法向只旋转，协方差按其定义变换 | `src/luggage_perception/scripts/{semantic_segmenter_node,semantic_point_filter_node,luggage_detector_node}.py`; `src/luggage_perception/luggage_perception/box_geometry.py` |
| 容器入口估计/探索 | 加固/联动：opening pose 的 header、局部 aperture、观测点云同帧；视点和机器人目标明确边界；标定更新使相关旧目标/地图失效 | `src/luggage_msgs/msg/ContainerOpeningEstimate.msg`; `src/luggage_perception/luggage_perception/container_opening_estimator.py`; `src/luggage_bringup/scripts/{interior_explore_loop,explore_execution_utils,probe_execution_utils}.py` |
| 货舱地图、融合、落箱账本 | 改：container 坐标、显式 surface z 与 floor z；schema/geometry/calibration/map revision；Add/Remove/回读一致；state/confidence 不因高度迁移丢失 | `src/luggage_perception/scripts/cargo_volume_mapper_node.py`; `src/luggage_perception/luggage_perception/{cargo_volume_mapper,cargo_view_integration}.py` |
| 放置候选/堆叠/排序 | 改：候选箱中心 container z，box axis yaw container；移除跨模块体心基准；归一化 replay/live 输入后共享 contact 计算；评分使用派生高度 | `src/luggage_packing/scripts/placement_planner_node.py`; `src/luggage_packing/luggage_packing/{placement_solver,placement_reachability,free_space_model}.py` |
| pick pre_grasp/approach/attach/retreat | 加固：world 检测与候选的入口验证；测量顶面、吸附法向、TCP 几何清楚；偏心吸附保留箱体到工具变换；不把 pick 强行转为 container | `src/luggage_planning/scripts/{waypoint_generator_node,hardware_pick_driver}.py`; `src/luggage_planning/luggage_planning/{waypoint_generator,suction_candidate_waypoints,suction_pick_session}.py` |
| 抓取重试/逆退/abort | 加固：重放原请求记录的已验证目标、frame、目标 link 和标定身份；不能重新用另一帧解释 attach/approach；携物故障按现有状态规则处理 | `src/luggage_planning/luggage_planning/{suction_candidate_waypoints,suction_pick_session}.py` |
| 携物、place staging/transit/traverse/insert/release/retreat | 改：container 内路径几何；箱中心经抓取变换生成 TCP 目标；边界完整转 world；插入口法向、carry/ceiling 量标明语义；box yaw 与 tool yaw 分开 | `src/luggage_planning/scripts/waypoint_generator_node.py`; `src/luggage_planning/luggage_planning/{waypoint_generator,place_path_planner,place_selection_client}.py` |
| 占用扫掠与路径选择 | 改：portal/target/TCP、payload pose、地图必须同一 container 契约；selector service 与进程内路径分别覆盖；取消生产跨帧处默认 identity 回调 | `src/luggage_planning/scripts/trajectory_selector_node.py`; `src/luggage_planning/luggage_planning/{occupancy_place_paths,path_candidates,trajectory_selector,reachable_graph,grid_path_search}.py` |
| atlas / task grid / IK 离线产物 | 改：位置和工具姿态帧、yaw 周期、工具/负载变换、关节分支独立记录；build/query 一致；旧语义缓存拒绝或显式转换，重新认证 | `src/luggage_planning/scripts/reachability_atlas_builder.py`; `scripts/build_reachability_atlas_humble.py`; `src/luggage_planning/scripts/build_ikfast_task_grid.py`; `src/luggage_planning/luggage_planning/{reachability_atlas,atlas_runtime,reachable_task_grid}.py` |
| MoveIt、IK、碰撞世界 | 加固/联动：执行输入 frame 与目标 link；工具约束基准；world 场景与 container 地图边界；实机 lift/query_offset 的方向和基准显式；IK 用其模型根帧 | `src/luggage_planning/scripts/{motion_planner_node,scene_manager_node}.py`; `src/luggage_planning/luggage_planning/{motion_executor,planning_scene_client,pickup_collision}.py` |
| attach/detach/vacuum | 加固：PlanningScene payload 相对 link 的实际变换，与物理 attach 一致；偏心接触不退化成箱中心抓取。纯阀门开关无需坐标迁移 | `src/luggage_planning/luggage_planning/{planning_scene_client,vacuum_backend,vacuum_attach_utils}.py` |
| placed commit/verify/remove/replan | 改：测量箱位姿独立于计划槽位；转换为地图帧；frame/几何/标定版本和 request 身份贯穿；Add/Remove/再规划一致 | `src/luggage_msgs/srv/{AddPlacedBox,RemovePlacedBox,VerifyPlacedBox,IntegrateCargoView}.srv`; `src/luggage_perception/scripts/cargo_volume_mapper_node.py`; `src/luggage_planning/scripts/scene_manager_node.py` |
| 上层编排与启动参数 | 联动：不原样透传已改含义的消息；能力/版本检查；观察位姿是关节还是 Cartesian 分开；覆盖 hardware/sim profile，保留故障恢复语义 | `src/luggage_bringup/scripts/orchestrator_node.py`; `src/luggage_planning/launch/hardware_pick.launch.py`; `src/luggage_gazebo/launch/sim_world.launch.py` |
| 仿真、评测、GT、回放、RViz | 改：world GT 为独立参考，map dump 按新契约；修改各自手工 slot 转换、fixture、markers、导出器；旧日志走显式适配 | `src/luggage_gazebo/scripts/{place_only_eval_driver,motion_occ_eval_driver,pack_eval_driver,place_smoke_driver,pick_retreat_eval_driver}.py`; `src/luggage_gazebo/luggage_gazebo/place_gt_dump.py`; `scripts/select_place_path_probe.py` |
| ROS1、未安装入口和历史工具 | 隔离：明确 legacy-only，禁止接新消息；将来启用需迁移。不能仅凭源码存在断言正在运行 | 各 `scripts/ros1_reference/`; `src/luggage_bringup/COLCON_IGNORE`; 各包 `CMakeLists.txt` |

表中目录展开式是文件定位简写，不是新模块或已执行批量修改。探索、物理 attach、
全部历史 eval 分支仍需实施前进一步逐调用审查；本次只确定必须纳入的边界。

## Omission detection

用户担心成立：只冻结文字，再逐处改数值，会同时保留旧、新解释并产生隐蔽错误。
建议冻结“契约及拒绝规则”，迁移期间先把遗漏变成入口错误，再更换数值表示。

1. 建立版本化入口：缺 frame/版本、未知旧 schema、缺 pose 参考点或不支持的倾斜
   明确失败。Header 不能表达 center/contact/TCP 或高度基准，需用专用类型/字段
   合同表达，不只加一个通用字符串。一个 batch 内可共用一次 header/scene ID。
2. 旧数据只进有名、可计数的 legacy adapter，指定来源和原语义。禁止根据数值大小
   猜 world/base/container，也不能给旧裸 Pose 默认填新 frame。能力协商独立于
   ROS 消息线格式兼容性；必要时用 v2 消息/服务显式隔离版本。
3. 边界转换无原地修改，记录原始输入与输出，集中提供 pose、point、vector、方向
   及有关协方差的正确变换。数值参数如 clearance 是长度，不得当坐标加平移。
4. 调用关系清单覆盖每条 producer → transport/serializer → adapter → consumer，
   区分安装、launch、真实 service/action、进程内调用、离线工具与 legacy；逐行记录
   已迁移/显式适配/已隔离与行为证据。启动时报告实际加载的包路径、代码/接口/产物
   版本，防止 src 已改而 install 或旧 overlay 仍在运行。
5. 入口拒绝日志建议用专门原因码，例如 FRAME_CONTRACT_MISMATCH、
   POSE_REFERENCE_MISMATCH、HEIGHT_DATUM_MISMATCH、CALIBRATION_REVISION_MISMATCH、
   ATLAS_SEMANTICS_MISMATCH。记录 request/observation ID、生产方/消费方、
   declared/expected frame、参考点、时间、转换/场景版本与 map revision。
   不把契约失败包装成 IK_FAILED、BIN_FULL 或空地图 fallback。
6. 不是每个目标都应使用同一 stamp：感知用采集时刻；机器人起始状态用其实际状态
   时刻；静态目标绑定场景标定版本。跨观测与执行若版本改变，按策略重建/拒绝，
   不能以“统一时间戳”为由读取过期机器人状态。
7. 离线行为验证须包含真实消息往返与各 service/action adapter，而非只测 helper。
   样例必须有非零 world 平移与高度、非正方形箱、非零容器 yaw、不同地板高度、
   堆叠、偏心接触、q/-q、两条 π 等价几何但不同工具分支，以及倾斜拒绝案例。
   错 frame、丢 header、旧 schema、错误版本、旧 atlas 应在规划/控制调用前被拒绝。
8. 数值错而标签对，运行时不一定能识别。必须有独立解析预期/几何参考：仅测 A→B→A
   往返不足，两头犯同一错误也会通过。坐标重表达不改变物理场景时验证相同世界几何；
   单独改变机器人与容器相对位姿则不可要求 IK/atlas 结果不变。
9. 最后才用有限仿真验证整链，包含真实 pick/place 接口、失败/重试与落箱再规划，
   T1 记录边界身份，失败冻结 T2 上下游输入和 TF 快照。按 debug-evidence 规则
   保留足够回放材料；不能用总成功率代替逐接口迁移覆盖。

以上是迁移机制和验证方向，尚未定义可派发任务的完整阈值、运行预算、命令与验收
矩阵。若要实施，需先完成该决策，不将此范围清单当成已经批准的运行计划。

## Limits

不能承诺“绝无漏网之鱼”。类型与版本检查能抓旧接口、错误元数据，独立几何对照
能抓部分错误数值，边界记录能定位首次分歧；三者缺一不可。Frame 字段不是数值
正确性的证明，hull 范围检查也不能证明帧正确。

## Pointers

- `docs/agents/reviews/2026-09-29_1453_frame-unification-review.md`
- `docs/architecture/frame_conventions_audit.md`
- `docs/architecture/perception_architecture.md`
- `docs/architecture/sensor_data_pipeline.md`
- `docs/architecture/production_orchestration.md`
- `docs/architecture/placement.md`
- `.cursor/rules/debug-evidence.mdc`
- `src/luggage_perception/CMakeLists.txt`
- `src/luggage_planning/CMakeLists.txt`
- `src/luggage_packing/CMakeLists.txt`
- `src/luggage_gazebo/CMakeLists.txt`
