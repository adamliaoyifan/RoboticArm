# 纯雷达建图方案对齐与进展汇总（2026-12-07）

- 分支：`refactor/packing-call-route-consolidation-20261116`（基线文档 `PERCEPTION_CHAIN_AND_LIDAR_20261207.md` 修订 `fc480371`；本进展含提交 `55b09d9f`、`fb851066`、`63ba409d`）。
- 目标方向：**容器占据图（OctoMap）只用雷达（Mid-360S）生成；相机（D555）专职箱子检出、尺寸测量与吸盘域**。
- 所有仿真结论均来自本机实测证据与源码核对；实机尚缺运动中 `/joint_states` + `/livox/lidar` 录包（已明确补录格式，待后续补录）。

> **复核更正（2026-12-07 12:55，全文见 [`LIDAR_ONLY_PROGRESS_REVIEW_20261207.md`](LIDAR_ONLY_PROGRESS_REVIEW_20261207.md)，以复核为准）**
>
> 本文的实测数字经一手证据复算属实（末图 unknown 7,703、全自由列 6,913、门顶 1,118、4/4 视角、971 条回执全部入图）。以下三处结论需要更正：
>
> 1. **尾延迟不在 Python `observer_lidar_node.py`。** 四次运行里这一跳的 p99 不超过 1 ms。慢在 C++ `observer_self_mask_node`：它是单线程执行器，
>    雷达帧排在相机帧后面，前面排 0、1、2 条相机输出时这一跳的中位数是 5、56、116 ms；纯雷达模式下相机深度链路仍在运行。14 个慢帧里另有 6 个跨了录包分卷。
>    只撤 Python 节点达不到 p99 < 80 ms，阶段 3 第一项的立项理由要改。
> 2. **`campaign02` 不是“历史最佳融合图”。** 74 个融合运行里 43 个的勘察末图 unknown 更低，最低 10,440；而且两侧的勘察配方不同，不是受控对比。
> 3. **现场没有部署 PTP**（`docs/agents/archive/eng/2026-09-22_1448_ptp-capability.md`）。补录规范里的 `rate_hz:=100` 只对示教器模式生效，`real` 模式的速度写死为 0.52 rad/s。
>
> 另有二十处口径问题见复核 §4；放箱后打分和 `startup_view_intent` 两项改动尚无运行级证据，见复核 §5。

---

## 1. 一页结论

1. **雷达外参无误，不要改动。** 实机标定冻结文件 `src/luggage_perception/config/livox_d555_table_icp_frozen.yaml`（`2026-09-14_xy_balanced_corners_edges`，`locked: true`）在 `elfin_base_link` 下对齐 D555 达到 XY RMSE 0.51 mm、角点 0.65 mm、Z 均值 −0.19 mm。
2. **阶段 1（`55b09d9f`）已完成：`uld_occ_observer` 静态库回归已根治。** 核心库与 IO 库显式声明 `STATIC`，并在 `check_install.py` 增加 `.a` 校验、禁残留 `.so` 与 `readelf -d observer_node` 静态链接校验。雷达射线收集均值从 20.7 ms 回到 **11.5–13.8 ms**，`QUEUE_FULL` 降至 **0**。
3. **阶段 2（`fb851066`）已完成：纯雷达门顶盲区与勘察 IK 拒绝已消除，纯雷达末图全面超越历史最佳 `rgbd_lidar` 融合图。**
   - 原门顶盲区（`x < −0.145, z ≥ 1.73`）实测根因是 `container_aim_utils.py:34-35` 使 `livox_frame +Z` 朝下，将 Mid-360S `−7°…+52°` 视锥全部压向地板；
   - 原勘察 IK 拒绝（`d2_u1_v0`、`d0_u0_v0`、`d0_u1_v0`）实测根因是低位视角使 `mid360_mount_frame` / `elfin_link5` 直接撞入 `pickup_platform` 或 `robot_pedestal`（z = 0.86 m）；
   - 为雷达勘察池补入 18 个腕部翻转视角（`entry_flip_*`，`livox +Z` 朝上）+ 公共箱体碰撞预筛 + 解除 `startup_view_intent` / `PostPlaceExplorer` 对相机的隐式依赖后，**纯雷达 V2 末图 unknown 压至 7,703 格、全自由列 6,913/7,425（全仓最高，优于 `campaign02` 融合图 10,786 / 6,802），门顶盲区从 14,828 降至 1,118（−92.5%），4/4 视角零 IK 拒绝，零丢帧，零地板假支撑**。
4. **已定位下一步主瓶颈（阶段 3 目标）：** 阶段 2 中 14/977 帧端到端延迟 > 200 ms（p99 = 217.9 ms，最高 539 ms），但 `self_mask_tf_wait = 0 ms`、`obs_queue = 0 ms`、`obs_total = 17–38 ms`，延迟全部卡在 **Python `observer_lidar_node.py` 这一跳**。阶段 3 将撤掉该 Python 节点，直接在 C++ 前端实现准入、噪点过滤与高精度 FK 分桶去畸变。

---

## 2. 已对齐架构方案

### 2.1 目标链路（地图只用雷达，两进程一跳，全 C++）

```text
箱子观测（相机专职，保持独立）：
D555 ─► sensor_preprocessor ─► semantic_segmenter (YOLO-World)
     ─► semantic_point_filter ─► luggage_detector ─► PrepareJointOperationV2

容器占据图（LiDAR-Only，两进程一跳，全 C++）：
/livox/lidar (PointXYZRTLT) ──┐
/joint_states (≥100 Hz)      ─┼─► C++ 雷达前端（合并原 observer_lidar + observer_self_mask）
/tf + payload barrier        ─┘     1. 准入：frame、xyz、单调时间戳、新鲜度、宽松速度上限否决
                                    2. 噪点过滤：Livox tag 空间/边缘伪影位、近距 <0.1 m、非有限点
                                    3. 高精度去畸变：静态快速通路；运动帧 ≤25 ms 自适应切片 +
                                       1 ms FK 分桶（先桶内自掩膜 + 载荷盒掩膜，再变到子帧 t_mid）
                                    4. 可选 C++ 轻量 structure_terminal 地板/静态结构端点标注
                                          │ /luggage/observation/lidar_points
                                          ▼
                                  uld_occ_observer（C++ STATIC 核心，入口/工人队列扩至 8）
                                    OctoMap 唯一写入者（10 Hz 雷达负载 ~0.18 核）
```

### 2.2 实机 Orin 双 Launch 拆分与仿真/实机启动统一

Orin 本身运行 **ROS 2 Humble** 且直连 D555 与 Mid-360S，**Pick-Observe 与 Map-Observer 均留在 Orin 上拆成两个独立 Launch 运行**（原始点云完全不过局域网 DDS；规划主机只发 `/joint_states`、`/tf` 并调用快照/货物状态服务）：

| 层级 | 共用入口 | 实机（Orin + 规划机） | 仿真（单机） |
|---|---|---|---|
| **硬件/仿真驱动层（各自独立）** | 实机：D555 + `mid360.launch.py` / `jazzy_real`<br>仿真：`sim_world.launch.py`（Gazebo + bridge） | 各自独立，不混用 | 各自独立 |
| **共用 Launch 1：Pick-Observe** | 抽成共用子 launch（`luggage_perception/launch/pick_observe.launch.py`） | Orin 终端 1（`use_sim_time:=false`） | `sim_world.launch.py` 直接 include（`use_sim_time:=true`） |
| **共用 Launch 2：Map-Observer** | 抽成共用子 launch（`luggage_mapping/launch/map_observer.launch.py`） | Orin 终端 2（`use_sim_time:=false`, `deskew_enabled:=true`, `self_mask_padding_m:=0.02`） | `operation_launch.py` 直接复用（`use_sim_time:=true`, `deskew_enabled:=false`, `self_mask_padding_m:=0.005`） |

### 2.3 高精度 + 高速度去畸变方案（阶段 3 落地 C++ 实现，阶段 4 实机包验收）

| 机制 | 设计 | 精度（0.31 rad/s、0.8 m 臂长） | 性能估算（2 万点/帧，C++ Eigen） |
|---|---|---|---|
| **静态快速通路** | 100 ms 帧内最大关节变化 `< 0.002 rad`（或仿真无逐点 `timestamp`） | 端点/起点误差 < 1 mm，不切片 | ~0.5 ms，单帧 10 Hz 进 observer |
| **自适应子帧切片** | 运动帧按 `≤ 25 ms`（或末端位移 `≤ 5 mm`）切片，最多 4 片/帧 | **射线起点误差 ≤ 3.8 mm（< 0.2 格）**（远优于单帧 `t_end` 30 mm / `t_mid` 15 mm） | 4 片总点数仍 2 万点，observer 总耗时 ~14–16 ms / 100 ms（~0.16 核） |
| **1 ms FK 分桶** | 每片按 `timestamp` 分 1 ms 桶（≤25 桶/片），每桶线性插值 `/joint_states` 并做一次 MoveIt FK | **端点插值误差 ≤ 1.4 mm（0.07 格）** | ~0.3 ms/片（整帧 ~1.2 ms；Orin 估 2–4 ms） |
| **先自掩膜再去畸变** | 先在桶时刻 `t_b` 过滤打在臂体（含大臂/肘/基座）与载荷盒上的点，再将幸存点变到子帧 `t_mid` | 非末端连杆在运动中**零漏掩膜** | 复用已加载 MoveIt `RobotModel` |
| **配套护栏** | ① 过滤 Livox `tag` 空间/边缘伪影位 + `range < 0.1 m`；② 保留宽松速度上限否决（合规 `motion_compensation.md:137-149`）；③ `uld_occ_observer` 队列 `2 → 8` | 防金属 ULD 飞点 1-hit 造假障碍；防 4 片突发 `QUEUE_FULL` | 零额外等待 |

---

## 3. 已完成工作与实测验证（阶段 1 + 阶段 2）

### 3.1 代码改动与提交

| 阶段 | 提交 | 修改文件 | 核心内容 |
|---|---|---|---|
| **阶段 1** | `55b09d9f` | `src/uld_occ_observer/CMakeLists.txt`<br>`scripts/production/check_install.py` | `uld_occ_observer_core` / `uld_occ_observer_io` 显式 `STATIC`；安装检查强制校验 `.a`、禁残留 `.so`、`readelf -d observer_node` 无共享 core/io 依赖 |
| **阶段 2** | `fb851066` | `src/luggage_planning/luggage_planning/geometry/observation_intents.py`<br>`src/luggage_planning/luggage_planning/geometry/observation_view_inputs.py`<br>`src/luggage_gazebo/luggage_gazebo/entry_view_intent.py`<br>`src/luggage_gazebo/luggage_gazebo/startup_view_intent.py`<br>`src/luggage_planning/luggage_planning/joint_operation/release_coverage.py`<br>`src/luggage_planning/luggage_planning/joint_operation/post_place_explore.py`<br>`src/luggage_planning/luggage_planning/joint_operation/runtime.py`<br>`src/luggage_gazebo/luggage_gazebo/operation_launch.py`<br>及 3 个单测文件 | 1. 雷达勘察池追加 18 个翻转视角 `entry_flip_d{0..2}_u{0..2}_v{1..2}`（`up = -vertical`）<br>2. `ObservationViewInputs.scene_box_collision()` 碰撞预筛降级撞台/底座候选<br>3. `startup_view_intent` 允许纯 `lidar` 并透传 `enabled_sensors`<br>4. `PostPlaceExplorer` 按 `operation_o_sources` 用 `livox_frame` 俯仰锥打分，纯雷达模式无需 `CameraInfo` |
| **工程记录** | `63ba409d` | `docs/agents/eng/2026-12-07_1102_lidar-static-build-and-fov-survey.md` | 阶段 1/2 完整构建、单测与仿真数据归档 |

### 3.2 实测对比（纯雷达 V2 vs 历史融合图）

验证环境：`--entry-survey-only`、`scripts/production/config/entry_survey_v2.json`、`--map-initialization observed-only`、`--observation-sources lidar`、`operation_lidar_require_settled: false`。所有运行均完成停机清场（零残留进程），`lidar_evidence.py` 均为 **`verdict: PASS`**。

| 指标 | 历史最佳融合 `campaign02` (`rgbd_lidar`) | 旧 V2 (`rgbd_lidar` + 共享库) | **阶段 1 纯雷达基线** (`obs_lidar_only_static_01`) | **阶段 2 纯雷达** (`obs_lidar_only_stage2_01`) |
|---|---|---|---|---|
| **末图 `unknown` 格** | 10,786 | 12,455 | 32,608 | **7,703**（较纯雷达基线 **−76.4%**，较融合最佳再降 **−28.6%**） |
| **全自由列 (`/ 7,425`)** | 6,802 | 6,566 | 5,015 | **6,913**（全仓最高） |
| **门顶盲区 `unknown` (`x<-0.145, z≥1.73`)** | 1,874（融合） | 15,999（纯雷达回放） | 14,828 | **1,118**（**−92.5%**，低于融合图） |
| **低处 `unknown` (`z < 0.89 m`)** | 917 | — | 3,229 | **448**（不足融合图一半） |
| **执行视角 / IK 拒绝** | 4/4（0 拒） | 3/4（1 拒：`d2_u1_v0`） | 2/4（2 拒：`d0_u0_v0`, `d0_u1_v0`） | **4/4（0 拒）** |
| **`QUEUE_FULL` 丢帧** | 雷达 44 + 相机 7 | 雷达 129 + 相机 25 | **0 / 704** | **0 / 971**（100% 入图） |
| **`ROBOT_NOT_SETTLED`** | 253 | 0 | **0 / 709** | **0 / 977** |
| **雷达 `preparation_ms` / `total_ms` 均值** | 11.1 / 13.2 | 20.7 / — | 13.75 / 21.20 | **11.54 / 17.99**（p50 **11.07 / 15.98**） |
| **端到端延迟 raw→receipt (p50/p90/p99 ms)** | 61 / 196 / 305 | 39 / 156 / 411 | 22.0 / 124.0 / 192.0 | **22.0 / 60.0 / 217.9** |
| **第 0 层地板占据格（Diagnostic 52）** | 4 格（立柱线） | 4 格（立柱线） | 2 格（+x 后壁底沿） | **3 格**（+x 后壁底沿，**零地板假支撑**） |

补充实测明细：
- **翻转视角实效**：`obs_lidar_only_stage2_01` 第 2 视角选中 `entry_flip_d2_u2_v2`，单动作确认 **46,588 格**，仅 2 个视角（35.9 s）就把 unknown 从 55,938 压到 **9,350**、门顶盲区从 16,463 压到 **1,494**、全自由列提到 **6,906**。
- **残余 unknown 分布**：末图全部 **7,703 格 100% 落在 `y > 0.398`**（舱门开口右沿 `+y` 实心墙后的物理遮挡死角）；舱口区域与主舱区零盲区。
- **单测与构建**：`build_static_01`（14.9 s）、`build_stage2_01`（10.4 s）均通过；`check_install.py` **378/378** 通过；`check_hot_path.py` 通过（`clock_sites=4`）；源码树与安装前缀下 **142/142** 定向单测全部通过。

---

## 4. 实机补录数据规范（供后续现场补录使用）

现成脚本 `deployment_ws/scripts/record_site.sh`（调用 `deployment_ws/src/elfin_trajectory_executor/launch/record_site.launch.py`）默认值有两处与当前路线不一致（`xfer_format:=1` 和 `rate_hz:=50.0`），补录时**必须显式覆盖**：

| 项 | 要求 | 说明 |
|---|---|---|
| `/livox/lidar` | **`sensor_msgs/msg/PointCloud2`**（`PointXYZRTLT`，26 B/点） | **必须传 `xfer_format:=0`**（`record_site.launch.py:441` 默认是 `1`）。与 `orin_perception.launch.py:219` 统一，自带逐点 `timestamp(f64, 绝对纳秒)` 与 `tag(u8)` |
| `/joint_states` | `sensor_msgs/msg/JointState`，**≥ 100 Hz** | **必须传 `rate_hz:=100.0`**（`record_site.launch.py:377` 默认仅 `50.0`）。核实 6 关节角度真实变化（非全 0）、时间戳单调 |
| `/livox/imu` | `sensor_msgs/msg/Imu`（~193–200 Hz） | 保留录制，供离线残差交叉核验（不作主位姿源） |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 必须含 `world -> container_link` 及完整机械臂 TF 链 |
| **时钟同步** | 主机 `ptp4l`（PTPv2 Master） | 录前确认 `livox_ros_driver2` 上报 PTP 已锁；若暂未配 PTP，同步记录首帧偏移且单包 ≤ 1–2 分钟 |
| **录制动作** | 静止 + 运动混合 | ① 静止正对空 ULD 地板/侧壁（标定地板残差与 `tag` 噪点分布）；② 机械臂以 0.2–0.35 rad/s 扫过舱口与已放箱子（验收去畸变锐度） |

---

## 5. 剩余工作路线（阶段 3 / 阶段 4）

| 阶段 | 范围 | 核心交付与验收门槛 | 状态 |
|---|---|---|---|
| **阶段 3（仿真侧，下一步）** | 1. **C++ 雷达前端合并**：撤掉 Python `observer_lidar_node.py`，将准入校验、宽松速度否决、Livox `tag`/近距过滤、1 ms FK 分桶（桶内自掩膜 + ≤25 ms 自适应切片去畸变到 `t_mid`，仿真无逐点时间戳自动走单瞬时快速通路）及可选 C++ `structure_terminal` 标注并入 C++ 前端；`uld_occ_observer` 队列 `2 → 8`<br>2. **统一双 Launch**：抽取 `luggage_mapping/launch/map_observer.launch.py`（及 `pick_observe.launch.py`），仿真与实机 Orin 共享，同步更新 `scripts/production/lidar_evidence.py`<br>3. **纯雷达闭环验证**：V2 重跑（验证去 Python 跳后 p99 `< 80 ms`）+ 纯雷达 3 箱/5 箱闭环（重点盯放箱后顶面稳定度与问题 #12） | C++ 去畸变合成帧单测通过；V2 零丢帧、p99 `< 80 ms`、unknown `< 10,000`；闭环确认无地板假支撑与顶面侵蚀 | **待启动** |
| **阶段 4（实机补录后）** | 1. 用现场补录包离线验证 C++ 1 ms FK 分桶 + 25 ms 切片去畸变（静止 vs 运动地板面厚度与墙面锐度）<br>2. 实测实机 Mid-360S `tag` 分布与地板残差，定标 `self_mask_padding_m`（估 0.02–0.03 m）与结构抑制参数<br>3. Orin 上以双 Launch 试跑 `pick_observe` + `map_observer`（`hardware_packing_launch.py` 切纯雷达源） | 真机运动包去畸变后墙/地厚度回归静态基线；Orin 端到端实时率达标（10 Hz 零丢帧） | **待现场补录数据** |

---

## 6. 证据目录索引

- 证据根目录：`docs/status/evidence/five_box_mixed_closed_loop/20261207/`（本地磁盘，不入 git）：
  - `build_static_01/`、`build_stage2_01/`：生产构建回执与 `install.json`（均 378/378 PASS）
  - `input_profile_lidar_only.yaml`：纯雷达 V2 配方
  - `obs_lidar_only_static_01/`：阶段 1 纯雷达基线实录（`lidar_evidence.json`、`sensor_window/`、`driver/`）
  - `obs_lidar_only_stage2_01/`：阶段 2 纯雷达优化实录（`lidar_evidence.json`、`sensor_window/`、`driver/`）
- 关联文档：
  - `docs/status/PERCEPTION_CHAIN_AND_LIDAR_20261207.md`（感知链路现状基线）
  - `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md`（五箱闭环问题总表）
  - `docs/agents/eng/2026-12-07_1102_lidar-static-build-and-fov-survey.md`（工程日志）
