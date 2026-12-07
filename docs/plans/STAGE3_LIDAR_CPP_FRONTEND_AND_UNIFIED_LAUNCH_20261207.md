# 阶段 3 执行计划：C++ 雷达前端整合、统一双 Launch 与纯雷达闭环验证（2026-12-07）

- parent: `LIDAR-STAGE3-20261207`
- baseline_branch: `refactor/packing-call-route-consolidation-20261116`
- baseline_commit: `5e1a0a217067c48cdadfdc03c43b5f8ca858070b`
- planner_reviewer: `cursor / gemini-4-neon`（`reviews` / scheduler）
- eng_owner: `codex / gpt-6-astra`
- status: `approved`

## 1. 背景与基线核实（截至 `5e1a0a217`）

- 阶段 1（`55b09d9f`）已修复 `uld_occ_observer` 共享库回退并固化静态链接检查；阶段 2（`fb851066`）补齐雷达翻转视角与碰撞预筛并解除 `PostPlaceExplorer`/`startup_view_intent` 对相机的隐式依赖；`c68754df1` 已在纯雷达模式下停用 `observer_depth_node.py`，将纯雷达 V2 实测推至 `QUEUE_FULL=0`、端到端延迟 **p50 19 / p90 43–45 / p99 60–64 ms**、末图 `unknown=7,623`、全自由列 `6,917/7,425`（`e4ada73d1`）。
- Python 门节点 `observer_lidar_node.py` 在仿真 11.5k 点下转发延迟约 1 ms，但**无法承接实机 20k 点 @ 10 Hz 的逐点 FK 去畸变、Livox `tag` 滤波与结构面标注**，且额外增加一个进程与一次完整点云 DDS 序列化。
- 阶段 3 的产品与架构目标：
  1. 在 `uld_occ_observer` 中将入口与工作队列容量参数化（默认保留 `2` 兼容历史 S1/G3 契约，生产/双 Launch 配 `8` 承接运动切片突发）；
  2. 将雷达准入校验、合规宽松速度否决、Livox `tag`/近距噪点过滤、**1 ms FK 分桶（先桶内自掩膜 + 载荷盒掩膜，再变换到子帧 `t_mid`）+ `<=25 ms` 自适应运动切片去畸变**、静态快速通路与可选 C++ `structure_terminal` 标注全部模块化落地到 C++ `observer_self_mask_node`，撤掉 Python `observer_lidar_node.py` 转发跳；
  3. 抽出仿真与实机 Orin 共用的双 Launch（`map_observer.launch.py` 与 `pick_observe.launch.py`），并同步更新 `lidar_evidence.py`（兼容历史 3 云与新直连 2 云链路）、`simulation.py`、`joint_operation_sim_driver.py` 与 `check_install.py`；
  4. 通过离线合成帧门控 **G3-A**、纯雷达 V2 复测门控 **G3-B** 与纯雷达三箱闭环门控 **G3-C**。

## 2. 子任务 DAG 与验收门槛

### ST-3A：`uld_occ_observer` 可配置队列容量（`depends_on: none`）

- **文件域**：`src/uld_occ_observer/`（`include/uld_occ_observer/observation_ingress.hpp`、`src/observation_ingress.cpp`、`include/uld_occ_observer/observation_worker.hpp`、`src/observation_worker.cpp`、`src/observer_node.cpp`、测试）。
- **实现要求**：
  - `ObservationIngress(std::size_t capacity = kCapacity)`（默认 `2`，合法范围 `1..64`，非法抛错）与 `ObservationWorker(ObservationStore&, EvidenceHook = {}, std::size_t queue_capacity = 2)`（合法范围 `1..64`）。
  - `observer_node` 声明 ROS 参数 `ingress_queue_capacity`（默认 `2`）与 `worker_queue_capacity`（默认 `2`），满队仍严格返回 `QUEUE_FULL`（严禁静默覆盖丢帧）。
  - 保持 `uld_occ_observer_core` / `uld_occ_observer_io` `STATIC` 构建不变。
- **必过测试与指标**：
  - 原有 `test_repair_s1_behavior`、`observer_hot_path_disassembly`（`clock_sites=4`）与全部可运行 `ctest` 零回归通过；
  - 新增容量 `8` 行为测试：连续压入 8 条全部入队、第 9 条严格返回 `QUEUE_FULL`，以及容量 `0`/`65` 非法构造拒绝测试。

### ST-3B：C++ 雷达前端模块化整合与 FK 分桶去畸变（`depends_on: ST-3A` 串行提交，代码域独立）

- **文件域**：`src/luggage_perception/`（新增 `src/lidar_admission_and_filter.{hpp,cpp}`、`src/lidar_fk_deskew.{hpp,cpp}`；改造 `src/observer_self_mask_node.cpp`、`CMakeLists.txt`；新增 C++ `gtest` 测试）。
- **实现要求**：
  - **模块 A（`lidar_admission_and_filter` — ROS 无关纯 C++）**：
    - 帧名校验（`lidar_frame`）、`x/y/z`（float32/float64）布局校验、严格递增采集时间戳与新鲜度检查（`max_age_s=1.0`）；
    - 两档运动门（符合 `docs/architecture/motion_compensation.md:137-149`）：`require_settled=true` 沿用 0.5 s 内 6 关节最大位移 `<0.01 rad`（拒绝返回 `ROBOT_NOT_SETTLED`）；`require_settled=false` 启用基于关节位置差分的宽松速度上限否决 `max_joint_velocity_rad_s`（默认 `1.5 rad/s`，严禁积分 `velocity` 字段，超限返回 `ROBOT_VELOCITY_EXCEEDED`）；
    - 点过滤：剔除 `non-finite`、零点、`range < min_range_m`（默认 `0.1 m`）；若存在 `uint8 tag` 字段且 `filter_livox_tag=true`，按可配置 `livox_tag_reject_mask`（默认 `0x0F`，过滤低 4 位空间噪点与边缘伪影）剔除噪点，无 `tag` 字段自动跳过；
    - 可选 C++ `structure_terminal` 标注：支持多平面残差带 JSON 配置并写入 `uint8 structure_terminal` 字段（默认空关闭、零开销）。
  - **模块 B（`lidar_fk_deskew` — MoveIt `RobotModel` + `Eigen`）**：
    - 有界 6 关节位置轨迹环缓（保留 `1.0 s`，按 stamp 裁剪、校验单调）；
    - **静态/仿真快速通路**：无逐点 `timestamp` 字段（Gazebo `gpu_lidar`），或 `deskew_enabled=false`，或帧内关节最大变化 `< static_joint_delta_rad`（默认 `0.002 rad`）时，走单瞬时通路（1 次掩膜、保持原 `header.stamp`、`deskewed=false`）；
    - **运动高精度通路**（有逐点 `float64 timestamp` 且 `deskew_enabled=true` 且臂在动）：按 `<= max_slice_duration_ms`（默认 `25.0 ms`）与 `livox_frame` 起点位移 `<= max_slice_origin_travel_m`（默认 `0.005 m`）自适应切 1..4 片，取每片中心参考时刻 `t_mid`（严格递增）；片内按 `1.0 ms` 分桶，每非空桶线性插值 `q(t_b)` 并用 `moveit::core::RobotState` 做一次全连杆 FK；**先在 `t_b` 时刻做全机械臂碰撞体（含基座/大臂/肘部非随动连杆）与载荷盒（`ObserverPayloadMask::at(t_b)`）自掩膜**，再把幸存点按 `inv(T_base_livox(t_mid)) * T_base_livox(t_b) * p_i` 变到 `t_mid` 输出；
    - **Fail-closed**：`/joint_states` 未覆盖 `[t_min, t_max]` 或载荷 `PENDING` 时整帧拒绝，严禁外推或回退最新位姿。
  - **节点改造（`observer_self_mask_node.cpp`）**：
    - 直接订阅 `lidar_topic`（默认 `/livox/lidar`，`SensorDataQoS`）与 `/joint_states`（独立回调组，避免 100 Hz 关节回调阻塞点云）；保留 `/luggage/observation/optical_points_unmasked` 订阅供 RGB-D 回归；
    - 发布 `/luggage/observation/lidar_points`、`/luggage/observation/lidar_status` 与 `/luggage/observation/self_mask_status`；保持 `/luggage/observation/set_payload_mask` 屏障服务不变。
- **必过测试与量化指标（G3-A 核心）**：
  - 合成运动帧（20,000 点、100 ms、6 关节复合运动 max `0.31 rad/s`、0.8 m 力臂）：还原平面残差 **p99 `<= 3.0 mm`**，子帧最大射线起点偏移 **`<= 5.0 mm`**，子帧 `t_mid` 严格递增；
  - 运动中打在移动 `elfin_link3/4/5` 与载荷盒的点剔除率 **100%**，背景有效点误删率 **0%**；
  - 开发机 Release 编译单帧（20,000 点运动帧含 `tag` 滤波 + 4×25 ms 切片 + 1 ms FK + 自掩膜）处理耗时均值 **`<= 5.0 ms`**、p99 **`<= 8.0 ms`**；
  - Fail-closed：关节缺口拒绝 **100%**、超速 `ROBOT_VELOCITY_EXCEEDED` **100%**、`PENDING` 屏障拒绝 **100%**、Livox `tag` 噪点与 `<0.1 m` 近距点剔除 **100%**。

### ST-3C：双 Launch 统一、仿真/实机接线与证据判官更新（`depends_on: ST-3A,ST-3B`）

- **文件域**：`src/luggage_mapping/`（`launch/map_observer.launch.py`、`luggage_mapping/composition.py`、`CMakeLists.txt`）、`src/luggage_perception/launch/pick_observe.launch.py`、`src/luggage_perception/launch/orin_perception.launch.py`、`src/luggage_gazebo/luggage_gazebo/operation_launch.py`、`src/luggage_gazebo/launch/sim_world.launch.py`、`src/luggage_gazebo/scripts/joint_operation_sim_driver.py`、`src/luggage_planning/luggage_planning/deploy/hardware_packing_launch.py`、`scripts/production/`（`lidar_evidence.py`、`simulation.py`、`check_install.py` 及单测）。
- **实现要求**：
  - 抽出 `map_observer.launch.py`（组装 `uld_occ_observer` 配 `ingress/worker_queue_capacity:=8` + C++ `observer_self_mask_node` 直连 `/livox/lidar` + 按源条件启动 `observer_depth_node.py`）与 `pick_observe.launch.py`（封装相机检测 4 节点），仿真 `operation_launch.py` 与实机 `hardware_packing_launch.py` / `orin_perception.launch.py` 共享同一套组成定义；仿真不再启动 `observer_lidar_node.py`（并保留 `c68754df1` 纯雷达不启动 `observer_depth_node.py` 的行为）；
  - 更新 `lidar_evidence.py` 同时支持旧 3 云链路（`raw -> settled -> masked -> receipts`）与新直连 2 云链路（`raw -> masked -> receipts`，当 `launch.json` 标记 `lidar_frontend: cpp_direct` 时触发），含对切片时间戳落在 `raw` 窗内的兼容校验；
  - 更新 `simulation.py` 录制清单、`joint_operation_sim_driver.py`（不强依赖已撤除的 `lidar_points_unmasked`）与 `check_install.py`；
  - 执行 `scripts/production/build.sh` 与 `scripts/production/check_install.py` 及全部受影响单测。
- **必过测试与指标（G3-A 完结）**：
  - `test_lidar_evidence.py`（旧 3 云全部用例 + 新 2 云正反控制用例）、`test_observation_source_selection.py`、`test_operation_launch.py`、`test_entry_view_intent.py`、`test_post_place_explore.py` **100% 通过**；
  - 用新版 `lidar_evidence.py` 回跑历史实录 `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_only_stage2_01` 仍返回 **`PASS`**；
  - `build.sh` exit 0 且 `check_install.py` **0 failures**（含静态 core/io 链接校验）。

### ST-3D：独占 Gazebo 槽位 — 纯雷达 V2 复测（G3-B）与三箱闭环验收（G3-C）（`depends_on: ST-3C`）

- **前提**：`ST-3A..3C` 全部提交且工作区干净，遵循 `.cursor/rules/sim-lifecycle.mdc`（启动前零残留 sim/bridge、启动后严格 1 个 `/clock`、跑完立即停机清场）。
- **门控 G3-B（纯雷达 V2 勘察，2 次独立运行 `obs_lidar_cpp_v2_01` / `obs_lidar_cpp_v2_02`，要求 2/2 全过）**：
  - 命令：`ROS_DOMAIN_ID=7 scripts/production/run.sh python3 scripts/production/simulation.py --evidence <fresh_run> --semantic-deps /home/adamliao/work/elfin_humble_ws/third_party/python/pydeps-frozen --build-receipt <build_stage3/manifest.json> --start --entry-survey-only --entry-survey-config scripts/production/config/entry_survey_v2.json --map-initialization observed-only --observation-sources lidar --profile-config <profile_stage3_lidar.yaml>`
  - 判据：`outcome == ENTRY_SURVEY_COMPLETE`、`capture_complete == true`、`residuals_after == []`、`lidar_evidence.verdict == PASS`；无 `observer_lidar_node.py` 进程；`QUEUE_FULL == 0`、`ROBOT_NOT_SETTLED == 0`、`ROBOT_VELOCITY_EXCEEDED == 0`；剔除录包分卷重启空档后端到端延迟 **p50 `<= 25 ms`、p90 `<= 50 ms`、p99 `<= 80 ms`**；`preparation_ms` 均值 `<= 14 ms`；末图 `unknown <= 10,000`、全自由列 `>= 6,800/7,425`、门顶 `unknown <= 1,500`、4/4 视角零 IK 拒；`iz == 0` 占据格 `<= 4` 且全在壁脚/立柱线（零地板假支撑）。
- **门控 G3-C（纯雷达三箱闭环，1 次运行 `three_box_lidar_cpp_01`，功能覆盖验证）**：
  - 命令：同上构建与 profile，改为 `--three-box --start --entry-survey-config scripts/production/config/entry_survey_v2.json --map-initialization observed-only --observation-sources lidar --capture-physics`（记录实测尺寸结果；若出现问题 #12 相机 YOLO 漏检则如实保留 T2 失败证据，不得私自降阈值或篡改相机模型）。
  - 判据：在地图/雷达链路侧要求 `QUEUE_FULL == 0`、`lidar_evidence.verdict == PASS`、端到端同分卷延迟 p99 `<= 110 ms`（含 20 Hz TF 相位）、无 `iz=0` 地板假支撑引发的 `SETTLED_BOX_ADMISSION_REFUSED`、放箱后 `PostPlaceExplorer` 雷达打分正常触发、已放箱顶面在后续周期统计顶格保持率（若出现侵蚀即冻结 T2 证据并定位原因）。

## 3. 调试证据与转储矩阵（遵循 `.cursor/rules/debug-evidence.mdc`）

| 边界 | T1 轻追踪 | 失败触发 | T2 冻结载荷 | 前后窗 | 预算与保留 | 回放/检查命令 |
|---|---|---|---|---|---|---|
| `/livox/lidar` → C++ `observer_self_mask_node` | `lidar_status` + `self_mask_status`（stamp、输入点数、tag/近距剔除、切片数、自掩膜剔除、tf_wait_ms、reason） | 非启动期 `REFUSED`、超速否决、同分卷延迟 >100 ms | `/livox/lidar`、`/joint_states`、`/tf`、`/tf_static`、`lidar_status`、`self_mask_status` | ±2 s | `<= 4 GiB/run` | `lidar_evidence.py --run <run>` + C++ 前端离线单测夹具 |
| `/luggage/observation/lidar_points` → `uld_occ_observer` | `/uld_occ_observer/receipts`（各阶段 ms、keys、status） | `QUEUE_FULL`、`OUT_OF_ORDER`、`iz=0` 假支撑、箱顶侵蚀 | `lidar_points`、`receipts`、`/tf`、`driver/*_observer_read_cells_response.cdr` | ±2 s + 完整快照 | 含在单次 4 GiB 内 | `observer_cli` 逐帧重放 |
| 勘察 / 放箱后探索 → 快照消费 | `entry_survey.json`、`startup_view_intent.json`、`explore_*.json` | IK 拒绝、探索覆盖不足、超时 | `startup_view_measured_joints.cdr`、`startup_view_ik_*.cdr`、完整页 | 触发事件全量 | 含在单次 4 GiB 内 | `driver/` CDR 解码核对 |

所有运行必须满足 `capture_complete == true` 且 `missing == []`；缺件、截断或无法 join 的运行记为 `incomplete_evidence`，不采信指标。
