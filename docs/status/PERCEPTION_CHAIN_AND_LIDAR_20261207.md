# 感知链路现状与雷达问题汇总（2026-12-07）

- 分支 `refactor/packing-call-route-consolidation-20261116`，写作时修订 `fc480371`；master `f9370ad9` 没有动。
- 本文写这个修订下**实际接线**的行为。事实后面带 `路径:行号`；数字注明来自哪次运行；标“推断”的是没有直接验证的解释。
- 规范在 `docs/architecture/`，与实现的差距集中列在第 8 节。逐箱问题见 `FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md`；**2026-12-07 后续对齐与阶段 1/2 落地进展（静态库修复、门顶盲区消除、纯雷达 V2 实测）见 [`LIDAR_ONLY_MAPPING_PROGRESS_20261207.md`](LIDAR_ONLY_MAPPING_PROGRESS_20261207.md)**。

## 0. 一页结论

1. **生产仿真配方里地图只用相机。** profile 把 `operation_o_sources` 设成 `rgbd`，雷达被挡在容器占据图之外
   （`src/luggage_gazebo/config/joint_operation.profile.yaml:10-13`）；启动只有一个固定的舱门视角，入场勘察默认不配。
2. **箱子观测与雷达无关。** 相机 → YOLO-World 框 → 掩码与对齐深度求交 → 顶面、支撑面、尺寸 → `DetectLuggage` → Prepare。
   雷达在这条链上没有任何输入。
3. **地图链是三个进程、两跳。** 相机和雷达各有一个 Python 门节点，汇进同一个 C++ 自掩膜节点，再进 C++ 观察者建 OctoMap。
   观察者是地图的唯一写入者。
4. **方向已定：地图只用雷达生成**（用户，12-06）。理由是时间对齐难、深度太稠密、频率和错帧都要迁就。
5. **雷达在运动中入图在仿真里成立**，但验证轮 V2 五项判据只过两项。没过的根因已经定位、还没修：
   观察者库从静态变成了共享库，每帧慢 1.47 倍；重视角的相机帧本身超过单线程预算。
   （12-07 上午更新：共享库已由 `55b09d9f` 修回静态；纯雷达勘察末图 unknown 7,703、全自由列 6,913，
   见 `LIDAR_ONLY_MAPPING_PROGRESS_20261207.md`；尾延迟的真实位置见 `LIDAR_ONLY_PROGRESS_REVIEW_20261207.md`。
   12-07 下午更新：纯雷达下停掉相机门节点后，V2 五项判据两次全过，入图延迟 p99 60–64 ms；
   三箱闭环第 1 箱全过，第 2 箱被相机侧的箱子观测拒绝。见 9.11。）
6. **只雷达的图差在视场，不在密度。** 多出来的 unknown 有 85% 在门口一侧顶部（x < −0.145 m、z ≥ 1.73 m），
   那里 98% 的格子落在雷达 −7°…+52° 的视场之外。
   （12-07 上午更新：勘察池加入腕部翻转视角后，门顶 unknown 降到 1,118。）
7. **去畸变的数据有了一半。** 现场配置下每个点带绝对时间；位姿按时间分桶算，2 万点一帧 1.6 ms，不需要多线程。
   缺的是一份臂在动时的 `/joint_states` 录包，以及雷达与主机的时钟对齐。官方只有一份 ROS1 参考实现。
8. **架构建议**：撤掉 Python 雷达门节点，把门和去畸变并进 C++ 自掩膜节点。属于产品改动，待定向。
9. **纯雷达图的代价是壁面有孔，孔在 +y 侧壁的表面层（12-07 晚）。** 同口径下纯雷达（含翻转视角）unknown 7,623、全自由列 6,917，
   好于 12-06 的融合图（12,455 / 6,566），低处 unknown 454 对 2,409；但结构格被标成自由 486 对 122，其中 +y 侧壁表面层 232 对 33。
   成因：仿真雷达落在壁面上的波束点阵比一格稀，斜穿邻格的射线给壁面格记“穿过”，证据上限 +3.51 只抵 9 帧穿过。
   实机是否也有，未验证。见 9.12。

## 1. 范围与三条部署

| 部署 | 入口 | 说明 |
|---|---|---|
| 仿真生产管线 | `scripts/production/simulation.py` → `src/luggage_gazebo/launch/sim_world.launch.py`，再加 `src/luggage_gazebo/luggage_gazebo/operation_launch.py` | 本文的主体。profile 是 `src/luggage_gazebo/config/joint_operation.profile.yaml`，每次运行复制一份 |
| 实机装箱 | 地图节点由 `src/luggage_mapping/luggage_mapping/composition.py` 给出，被 `src/luggage_planning/luggage_planning/deploy/hardware_packing_launch.py` 使用；感知是 `src/luggage_perception/launch/perception_site.launch.py`、`orin_perception.launch.py`；雷达驱动 `src/luggage_description/launch/mid360.launch.py` | 只核对了与相机、雷达有关的部分 |
| 离线 | 读包 `src/luggage_perception/luggage_perception/eval/bag_mcap_source.py`；回放与剖析 `src/uld_occ_observer/src/observer_cli.cpp`、`profile_cli.cpp` | 本文的按传感器回放和计时对比用的是 `/tmp/box4/` 下的临时回放器，易失 |

## 2. 总览

```text
相机支路：箱子观测
D555 ─► camera_bridge ─► depth_image_republisher ─► camera_info_alias
     ─► sensor_preprocessor ─► /luggage/preprocessed/camera/{color,depth}/*
            │
            ▼
     semantic_segmenter（YOLO-World）
            │ /luggage/semantic/{mask,instance_mask,yolo_detections}
            ▼
     semantic_point_filter ─► /luggage/semantic/cargo_points
            │
            ▼
     luggage_detector ─DetectLuggage─► DetectedLuggage + SuctionTopDomainV2
            │
            ▼
     operation_pickup / operation_readiness ─► PrepareJointOperationV2

地图支路：容器占据图
深度图 ─► observer_depth（Python 门）─► optical_points_unmasked ─┐
                                                                 ├─► observer_self_mask（C++）
雷达   ─► observer_lidar（Python 门）─► lidar_points_unmasked ───┘      │ {optical,lidar}_points
                                                                       ▼
                                                    uld_occ_observer（C++，OctoMap）
                                                    账本 → 入口队列 → TF → 工作线程 → integrate
                                                              │ 快照、回执、validity
                                                              ▼
                                          placement planner / prepare / 执行期复核
```

## 3. 传感器、坐标系与时间

### 3.1 传感器

| | 仿真 | 实机 |
|---|---|---|
| 相机 | Gazebo `rgbd_camera`，传感器名 `d435`，挂在 `camera_link`。15 Hz，640×360，水平视场 1.56005 rad，裁剪 0.26–3.0 m，帧 `camera_depth_optical_frame`（`src/luggage_description/urdf/realsense_d435.urdf.xacro:110-133`）。`ros_gz_bridge` 把它映到 `/camera/color/image_raw`、`/camera/depth/image_meters`、`/camera/depth/camera_info`（`src/luggage_gazebo/launch/sim_world.launch.py:895-914`）；`depth_image_republisher` 再把米制 32FC1 转成毫米制 16UC1 发 `/camera/depth/image_raw` | D555，彩色和深度都是 `640,360,15`（`src/luggage_perception/launch/perception_site.launch.py:188-196`）。话题 `/camera/d555/color/image_raw`、`/camera/d555/aligned_depth_to_color/image_raw`，帧 `d555_color_optical_frame` |
| 雷达 | Gazebo `gpu_lidar`，名 `mid360s`，挂在 `mid360_mount_frame`。10 Hz，360×32，水平 ±π，垂直 −0.122…0.908 rad（−7°…+52°），量程 0.1–40 m，测距分辨率 0.01 m，帧 `livox_frame`（`src/luggage_description/config/mid360_origin.xacro:38-46`、`src/luggage_description/urdf/eef_sensor_mount.urdf.xacro:111-141`）。栅栏扫描，没有逐点时间，不模拟 IMU（同文件 `:106-110` 的注释）。`/livox/scan/points` 映到 `/livox/lidar` | Mid-360S，`livox_ros_driver2`。`xfer_format "0"`（`perception_site.launch.py:138`），`publish_freq` 10（`mid360.launch.py:73`）。现场实测约 2 万点每帧，`/livox/imu` 约 193 Hz（`docs/status/ros2_bag_site_recording.md:71-72`） |

仿真里每帧雷达 11,520 个点，自掩膜后剩 5.9–10k。V2 录包 72.17 s 里有 `/livox/lidar` 722 条、`/camera/depth/image_raw` 1,093 条。

### 3.2 安装链

两个传感器都挂在末端适配器上，下面这些关节是锁定的（`docs/architecture/eef_sensor_frames.md:63-70`）：

| 关节 | xyz（m） | rpy（rad） |
|---|---|---|
| `elfin_end_link` → `suction_panel` | 0.0006 0 0 | −1.56451314 0 π |
| `suction_panel` → `eef_mount_adapter` | 0.021734 −0.033926 0.082591 | 1.51187936 −0.01424906 3.13751341 |
| `eef_mount_adapter` → `mid360_mount_frame` | 0.022 0.103 0.038 | 0 π/2 π/2 |
| `mid360_mount_frame` → `livox_frame` | 0 0 0.047 | 0 0 0 |
| `eef_mount_adapter` → `camera_link`，与 `d555_link` 同位姿 | −0.023249 0.099580 −0.052059 | 0.02901151 1.32524323 1.59953586 |

地图把点变到 `container_link`。容器内底 0.53 m、内顶 2.01 m、1.49 × 1.97 m，都是容器系的绝对坐标（`AGENTS.md` 的 ULD interior frames 一节）。

### 3.3 时间

- 仿真全用 `use_sim_time`。
- `/joint_states`：仿真里控制器管理器 100 Hz（`src/elfin_control/config/elfin_controllers_sim.yaml:19`）。实机由 `cps_telemetry` 发，
  约 100 Hz，但 09-08 那包里 10,757 条全是 0（`docs/status/ros2_bag_site_recording.md:67-78`）；0915 示教器包里连杆 TF 约 16 Hz（9 月回灌评测的记录）。
  **目前没有一份能用来做逐点位姿插值的实机录包。**
- `/tf`：V2 录包 72.17 s 内 1,442 条，约 20 Hz（`…/20261206/obs_lidar_10hz_01/sensor_window/metadata.yaml`）。
- 规范文档写仿真 `/joint_states` 是 50 Hz（`docs/architecture/motion_compensation.md:33-34`），已经过时。

## 4. 相机支路：箱子观测

### 4.1 节点

| 节点 | 启动 | 输入 | 输出 | 要点 |
|---|---|---|---|---|
| `sensor_preprocessor` | `sim_world.launch.py:950-968`，参数 `src/luggage_perception/config/sensor_preprocessor.yaml` | `/camera/color/image_raw`、`/camera/depth/image_raw`、`/camera/depth/camera_info`、`/joint_states` | `/luggage/preprocessed/camera/{color/image,color/camera_info,depth/image,depth/camera_info}`、`/luggage/preprocessed/status` | 彩色与深度按完全相同的时间戳配对，容差 0，等待上限 60 ms（`sensor_preprocessor.yaml:33-35`）。`enable_lidar_output: false`（`:25`） |
| `semantic_segmenter` | `sim_world.launch.py:1092-1099`，参数 `config/semantic_segmenter.yaml` | 预处理后的彩色图和内参、`/luggage/current_box` | `/luggage/semantic/mask`、`instance_mask`、`yolo_detections` | YOLO-World，`yolov8s-world.pt`，`cuda`（`semantic_segmenter.yaml:26-31`）。8 个文本提示词，类别映射里行李箱是 2（`:57-71`）。置信度门 0.2（`:48-50`）。本路线强制 `bbox_fill`（`joint_operation.profile.yaml:63`）。时序保持 5 帧过半（`:107-110`）。仿真里按平台平面做工作区判据（`:118-125`），实机关闭 |
| `semantic_point_filter` | `sim_world.launch.py:1100-1112` | 预处理深度图、`mask`、`instance_mask`、彩色内参、`/luggage/current_box` | `/luggage/semantic/cargo_points`、`obstacle_points`、`cargo_points_untracked` | 行李箱掩码内的像素用彩色内参反投影成 3D 点，隔 2 抽 1；点云的 `source` 字段区分 `measure` 和 `hold_track`；深度图与掩码按精确时间戳对齐 |
| `luggage_detector` | `sim_world.launch.py:1021-1056` | `cargo_points`、`yolo_detections`、预处理深度图和内参、`instance_mask`、`mask`、彩色图、`/vacuum/state`、预处理器状态 | `/luggage/perception/detection_frame`、`/luggage/suction_top_domain_v2`；服务 `/luggage_detector/detect_luggage`（`src/luggage_perception/scripts/luggage_detector_node.py:811-813`） | 见 4.2 |

### 4.2 一次观测怎么算出来

1. 驱动调 `DetectLuggage`，最多 1+4 次、每次隔 0.25 s，点云年龄不超过 2.5 s（`sim_world.launch.py:1046-1048`）。
2. **顶面**：实例框向内缩 5 px，取中部 30% 的深度中位数作种子，在 30 mm 带内取连通块，
   覆盖率不低于 0.35、像素不少于 200（`src/luggage_perception/luggage_perception/instance_depth_component.py:55-72`）。
   对连通块拟合平面，对凸包求最小外接矩形，得到世界系下的中心 XY、顶面 Z、偏航、宽和深
   （`dynamic_top_surface.py:538-571`）。
3. **高度**：顶矩形外 0.03–0.18 m 的环带里、低于顶面 0.15–0.60 m 的原始深度点，RANSAC 拟合支撑面，
   距离阈值 8 mm、至少 80 个点、至少两侧有支撑（`top_support_estimator.py:65-101`）。高度等于顶面减支撑面。
4. 尺寸和中心过 5 个样本、跨度不超过 1 s 的静止窗口，只保留横向范围和观测到的底，不让后来的小估计把它缩小
   （`geometry_window.py:31-62`）。
5. 同一帧深度上评估吸盘候选。

提交 `626a708e` 修的是第 2 步的种子。standard 箱被弱检出（置信度 0.27、框偏松）时，掩码路径的种子落到了平台深度上，
覆盖率过不了门，30 s 后报 `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE`。现在种子取中部 30%；
检出框嵌套时取包住大框至少 25% 的最小框（`semantic_segmenter.py:368-394`）。

### 4.3 接受与拒绝

| 环节 | 拒绝原因 | 条件 |
|---|---|---|
| 分割 | `outside_workspace`、`cargo_below_min_conf`、`outer_cargo_with_inner` | 框中心不在平台范围内；置信度低于 0.2；外框里还有内框 |
| 检出 | `DETECT_NO_CLOUD`、`DETECT_STALE_CLOUD`、`DETECT_TOO_FEW_POINTS`、`DETECT_LOW_CONFIDENCE`、`DETECT_TF_FAILED` | 点云缺失或过期；点数少于 50；置信度低于 0.70（`luggage_detector_node.py:375-376`）；采集时刻的 TF 取不到 |
| 顶面 | `DETECT_COMPONENT_*`、`DETECT_DYNAMIC_TOP_*` | 覆盖率不足、像素不足、没有连通块、没有平面 |
| 支撑面 | `DETECT_SUPPORT_*`、`geometry_not_settled` | 环带里点不够、样本间离散过大、时间戳对不上 |
| 交接 | `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE` | 高度或顶面无效、高度不是实测支撑、吸盘域与检出对不上（`src/luggage_gazebo/luggage_gazebo/operation_readiness.py:61-80`） |
| 规划 | `DETECT_FULL_GEOMETRY_REQUIRED` | 取箱授权时几何不全 |

### 4.4 交接给规划

- `PrepareJointOperationV2` 请求带 `detection`、`observation_id`（吸盘域的 sha256）和地图身份。
  放置尺寸取实测的 `(width, depth, height)`（`src/luggage_planning/luggage_planning/joint_operation/prepare_node.py:438`），持箱几何也由它冻结。
- “申报尺寸”只在评测里存在（`eval_declared_size`），而且必须落在实测的 0.85–1.35 倍内
  （`src/luggage_perception/luggage_perception/declared_size.py:19-42`）。位姿和高度始终取实测。
- 证据文件：`top_domain`、`detection_*`、`prepare_trace.json`、`cargo_geometry_transition.json`。

### 4.5 节拍与时延

- 语义链在原始链路上加 0.3–1.0 s，录到的过期年龄峰值 1.9 s（`sim_world.launch.py:1043-1046` 的注释）。
- YOLO 在 RTX 5090 上 3.5 ms 每帧，CPU 上 29 ms（`semantic_segmenter.yaml:28-29` 的注释）。Orin 上 CPU 约 1.2 s 每帧，只允许 CUDA
  （`src/luggage_perception/launch/orin_perception.launch.py:194-199`）。
- 抽稀：货物点隔 2 抽 1；支撑面深度隔 4 抽 1；地图用的深度像素隔 2 抽 1（profile `operation_depth_pixel_stride: 2`）。

### 4.6 仿真与实机的差别

| | 仿真 | 实机 |
|---|---|---|
| 相机驱动 | `camera_bridge`、`depth_image_republisher`、`camera_info_alias` | `realsense2_camera_node` 或 `d555_rgbd.launch.py`，外加 `d555_transport_adapter_node` 做采集时钟映射 |
| 预处理器 | 共用一份内参，配对容差 0，运动门关 | 两份内参，容差 50 ms 或 0，运动门开 |
| 分割 | `bbox_fill`，工作区判据开 | `yolo_world`，工作区判据关 |
| 检出 | 重试 4 次每次 0.25 s，点云年龄 2.5 s，发布吸盘域 | 重试 6 次每次 2.0 s，年龄 30 s 或 8 s；现场启动文件没有设置发布吸盘域 |

### 4.7 雷达在这一支路里的位置

没有。分割、点滤波、检出三个节点只订阅图像、掩码和相机点云；传感器源的选择只存在于地图支路
（`operation_o_sources`，`src/luggage_gazebo/luggage_gazebo/operation_launch.py:130-135`）。箱子检出和尺寸测量本来就用相机，
放好的箱子按测得几何写进地图（见 5.6），不靠传感器打点。

## 5. 地图支路：容器占据图

### 5.1 链路

三个进程：Python 门节点 → C++ 自掩膜节点 → C++ 观察者。门节点在代码里发布 `/luggage/observation/{optical,lidar}_points`，
启动文件把它改名成 `_unmasked`（`operation_launch.py:194-195`、`:205-206`）；自掩膜订阅 `_unmasked`，发布不带后缀的名字
（`src/luggage_perception/src/observer_self_mask_node.cpp:98-112`）。观察者由 `operation_map_launch.py:14-29` 按源选择话题；
`composition.py` 是同一份逻辑，只有实机装箱启动在用。
选 `lidar` 时相机门节点不启动（`operation_launch.py:189-195`，`c68754df1`）：地图不读深度射线，而自掩膜是单线程执行器。
`launch.json` 的 `observer_depth.adapter_started` 记录它有没有启动。

### 5.2 各阶段

**相机门节点 `observer_depth`**（`src/luggage_perception/scripts/observer_depth_node.py`，逻辑在 `src/luggage_perception/luggage_perception/observer_depth.py`）

- 订阅预处理后的深度图和内参、`/joint_states`。发布准入后的点云、准入前的诊断流 `optical_points_measured`、`/luggage/observation/status`。
- 参数：`pixel_stride`（内建 4，profile 2）、`max_rate_hz`（默认 0）。
- 处理：最新一对同戳的图和内参各转一次，缓存 8 对，超过 1 s 丢弃（`observer_depth.py:41-64`）。隔 stride 取像素反投影。
  这里不按深度范围滤波，观察者再按 0.52–6.0 m 滤。然后过静止门和限频（`:66-78`）。

**雷达门节点 `observer_lidar`**（`src/luggage_perception/scripts/observer_lidar_node.py`，逻辑在 `observer_lidar.py`）

- 订阅 `/livox/lidar`、`/joint_states`。发布点云和 `/luggage/observation/lidar_status`。
- 参数：`lidar_frame`、`lidar_topic`、`require_settled`（默认 true）、三个结构标定参数（默认空）。
- 处理：查帧名、xyz 字段、时间戳递增且在 1 s 内，可选静止门（`observer_lidar.py:18-30`）。
  配了结构标定文件时，按采集时刻的 TF 给每个点打 `structure_terminal` 标签（`observer_lidar_node.py:53-77`）。当前没有启用。

**自掩膜 `observer_self_mask`**（`src/luggage_perception/src/observer_self_mask_node.cpp`）

- 订阅两路 `_unmasked`，发布两路掩膜后的点云和 `/luggage/observation/self_mask_status`；服务 `/luggage/observation/set_payload_mask`（`:68-78`、`:97-112`）。
- 参数：`tf_wait_timeout_s` 0.2、`tf_poll_period_s` 0.01、`tf_queue_size` 8、`tf_queue_max_bytes` 16777216（`:51-54`）；
  `self_mask_padding_m` 默认 0，`require_payload_mask_barrier` 默认 false。仿真启动把填充设成雷达测距分辨率的一半，即 0.005 m，并打开屏障
  （`operation_launch.py:86-97`、`:205-207`）。
- 处理：用规划同一份 URDF 和 SRDF 建 MoveIt 机器人模型，每个碰撞体按 1:1 加填充（`:60-92`）。每帧按采集时刻取所有连杆的变换，
  取不到就整帧拒绝，不用最新的 TF 顶替（`:157-158`、`:177-182`）。落在体内的端点整条射线丢掉（`:190-192`）。
  吸附着箱子时再按工具系下的保守盒去掉端点（`:163-165`、`:194-202`）。TF 没到时每个传感器一条先进先出队列，最多等 0.2 s。

**观察者 `observer_node`**（`src/uld_occ_observer/src/observer_node.cpp`）

- 订阅 `cloud_topic` 和 `lidar_cloud_topic`，KeepLast 32、reliable（`:163-170`）。发布 `receipts`（`UpdateReceipt`，KeepLast 1024）、`health`、
  `validity`（JSON，transient_local）（`:115-155`）。
- 服务：`get_snapshot`、`wait_snapshot`、`read_cells`、`read_surface`、`query_freespace`、`apply_cargo_state_v2`、`initialize_empty`、
  `apply_verified_empty`、`get_validity`、`get_observation_status`、`get_resource_usage` 等（`:574-1285`）。
- 参数：`geometry_file`、`config_file`、`input_mode`、`optical_frame`、`sensor_id`、`lidar_frame`、`lidar_sensor_id`、`lidar_cloud_topic`、
  `cloud_topic`、`validity_max_age_ms`（默认 1000）（`:95-163`）。
- 路径：回调里查帧名，账本去重，进入口队列（容量 2）。适配线程按帧时间戳查 `container_link` 到点云帧的 TF，最多等 0.1 s，
  转成观测，进工作线程队列（容量 2），由它调 `ObservationStore::integrate`（`observer_node.cpp:316-397`、
  `observation_ingress.hpp:14`、`observation_worker.cpp:15`）。

### 5.3 状态串

| 阶段 | 状态 | 条件 |
|---|---|---|
| 相机门 | `OBSERVED_OPTICAL_RAYS` | 转换或准入成功 |
| 相机门 | `NO_FRESH_PAIRED_DEPTH` | 没有未消费的同戳配对 |
| 相机门 | `ROBOT_NOT_SETTLED`、`DEPTH_PACED_OUT` | 静止门不过；与上一放行帧落在同一个限频窗口 |
| 雷达门 | `OBSERVED_LIDAR_XYZ` | 准入 |
| 雷达门 | `LIDAR_FRAME_MISMATCH`、`LIDAR_XYZ_REQUIRED`、`NO_FRESH_LIDAR`、`ROBOT_NOT_SETTLED` | 帧名不对；缺 xyz 字段；时间戳不增或超过 1 s；静止门不过 |
| 自掩膜 | `FILTERED` | 成功 |
| 自掩膜 | `REFUSED: …`，带 `TF_WAIT_TIMEOUT`、`TF_QUEUE_FULL`、`TF_QUEUE_BYTE_LIMIT` 等 | 取不到采集时刻的 TF、队列满、载荷过渡未决 |
| 观察者 | `INTEGRATED` | 入图 |
| 观察者 | `QUEUE_FULL` | 入口队列或工作队列已满，各 2 格 |
| 观察者 | `DUPLICATE`、`LEDGER_FULL`、`EPOCH_MISMATCH`、`LIDAR_FRAME_MISMATCH`、`CONFLICT`、`NO_VALID_POINTS` | 账本与校验 |

### 5.4 载荷屏障

真空吸附前必须先拿到自掩膜的确认。载荷状态有 NONE、PENDING、ATTACHED 三种；要求屏障时启动即 PENDING，PENDING 期间整帧丢弃，
连自由射线一起丢；只有确认过的实测吸附才切到 ATTACHED，物理释放成功才回 NONE（`docs/architecture/sensor_data_pipeline.md:552-578`）。
自掩膜保留 64 个采集时刻的状态边界，迟到的帧在释放之前拍的仍按吸附形状处理。

### 5.5 计时字段

| 字段 | 覆盖范围 |
|---|---|
| `preprocessing_ms` | 进入 integrate 之后：锁等待、校验、指纹去重、深度范围滤波、变换 |
| `preparation_ms` | 射线投射与键去重，即 `grid_.collect` |
| `fusion_ms` | 写入、块批处理、收尾 |
| `total_ms` | integrate 开始到发布 |
| `queue_ms` | 进工作队列到出队 |
| `tf_wait_ms` | 自掩膜等 TF 的时间 |

共享库回退慢的是 `preparation_ms`（见 9.5）。

### 5.6 放好的箱子怎么进地图

传感器射线只写它照到的地方。整箱几何由货物权威写入：释放时 `release_pending`，定位后 `placed_retained`，有证据后 `settled`
（`src/luggage_planning/luggage_planning/joint_operation/cargo_transition.py:63-150`，客户端在
`src/luggage_mapping/luggage_mapping/observer.py:530-549`）。写入让 `map_revision` 加一，把盒子覆盖到的**已知且非占据**的格变成占据，
unknown 的格不动（`src/uld_occ_observer/src/cargo_geometry.cpp:30-67`）。旧服务 `apply_cargo_geometry` 现在固定回答 `CARGO_STATE_V2_REQUIRED`。

### 5.7 一次运行的配置

- `observer.yaml`：`clock_domain: ros`，`depth_z_min_m: 0.52`，`depth_z_max_m: 6.0`，`resolution_m: 0.02`。
- `geometry.yaml`：长 1.49、宽 1.97、内底 0.53、内顶 2.01、`frame_id container_link`、+y 侧斜面（0.55 起坡、0.9 以上到 0.985）。
- 相机抽稀 2、限频 10 Hz、雷达静止门关（V2 的 `input_profile.yaml`）。
- 源的选择：`operation_o_sources` 内建默认 `rgbd_lidar`（`sim_world.launch.py:81`），安装的 profile 是 `rgbd`。未登记的 profile 键会被拒。

## 6. 地图更新规则

- OctoMap 1.9.8 的二值贝叶斯：命中概率 0.7，穿过概率 0.4，占据阈值 0.5，钳位在 [0.1192, 0.971]
  （`src/uld_occ_observer/src/occupancy_grid.cpp:66-72`）。换成 log-odds：命中加 0.847，穿过减 0.405，范围 −2.0 到 +3.51，大于 0 即占据。
- **一次命中就让一个 unknown 格变成占据。** 三次穿过能抵掉一次命中；从钳位上限要九次穿过才翻回自由。
- 每帧一个 2 比特的位图去重：同一帧里一个格只记一次穿过，命中格从穿过表里删掉（`occupancy_grid.cpp:28-101`、`:148-150`）。
- 分辨率 0.02 m，单层。定义域是容器内腔加 +y 侧斜面，原点 (−0.745, −0.985, 0.53)，75 × 99 × 74 共 549,450 格
  （`geometry.cpp:16-45`）。射线裁剪在定义域内，端点在域内且活跃才记占据。推断：端点格本身不在射线经过的格子里，这是 OctoMap 库的行为。
- 写入顺序：先全部自由键，再全部占据键，最后更新内节点并剪枝（`occupancy_grid.cpp:220-241`）。
- `discretize_endpoints` 默认关。开启后通向同一端点体素的相邻射线被并成一条，状态翻转 158 格，不等价，不启用（V1a）。
- `structure_terminal`：每点一个字节，为 1 表示射线止于标定过的静态结构、不记占据。标签由雷达门节点打，当前没有标定文件。
- 观测去重：按传感器和观测号记 SHA-256 指纹，同号不同内容报 `CONFLICT`；每个传感器的时间戳必须递增（`observer.cpp:100-119`）。
- 读出时的合成顺序：传感器块 → 验证过的空 → 结构 → 货物（`verified_empty_store.cpp:22-27`、`observer.cpp:247`）。
- **融合只在地图层。** 两个传感器各自成一次观测写同一张图，命中和穿过概率相同，没有点级融合、传感器间时间对齐或按传感器加权。
  差别只有相机过深度范围滤波、雷达过有限点滤波。

## 7. 勘察、刷新与地图消费

### 7.1 启动观测与入场勘察

- 不配勘察时，驱动只做一个固定视角 `uld_aperture_aim` 再返回（`src/luggage_gazebo/luggage_gazebo/startup_observation.py:26-45`）。
  自适应启动视角池只在 `rgbd_lidar`、观测式或验证式初始化、且已有视角前快照时启用（`startup_view_intent.py:16-23`）。
- 配了 `--entry-survey-config`（v2：最多 4 个视角、总 600 s、回程预留 120 s、单视角 120 s，`scripts/production/config/entry_survey_v2.json`）：
  - 候选池 27 个：3 档距离、3 个横向位置、3 个高度，都对准舱口中心（`src/luggage_planning/luggage_planning/geometry/observation_intents.py:34-71`）。
  - 基准距离由相机内参拟合舱口得到（`startup_observation.py:110-116`）。只用雷达时也是如此，内参必须有效
    （`observation_view_inputs.py:158-168`）。
  - 打分对象是剩余的 unknown 格，最多抽 1,200 个。每个启用的传感器各算一个可见性掩码再取并集：相机用针孔投影和深度范围 0.52–6.0 m；
    雷达用 −7°…+52° 的俯仰锥和 0.1–40 m 的距离（`observation_view_inputs.py:241-274`）。视线还必须穿过舱口，不被公共箱子和机器人网格挡住。
    先用不算机器人遮挡的上界粗排，再对有希望的候选细算（`src/luggage_gazebo/luggage_gazebo/entry_view_intent.py:38-61`）。
    排序键是增益降序、关节行程升序、池内顺序。
  - 每个选中的视角只做一次原生 IK、一次运动。只有运动前的 IK 拒绝才换下一个候选，超时和运动失败直接终止勘察
    （`startup_observation.py:192-193`、`entry_survey.py:124-129`）。排序里没有可达性预检。
  - v1 要求整箱零 unknown，否则 `ENTRY_SURVEY_INCOMPLETE`。v2 只要图里有传感器证据就算完成，unknown 留给规划当阻塞（`entry_survey.py:147-153`）。

### 7.2 每次放箱之后

- 每次放箱都触发一次观测。先等一张入图时间不早于稳定时刻的快照（`joint_operation/runtime_ports.py:531-535`），
  再查箱顶投影的列是否被占据、顶高差不超过一格，比例达到 `min_support_ratio`（0.6）（`joint_operation/release_coverage.py:41-43`、
  `operation_launch.py:272`）。
- 策略 `top_fresh`：通过且新鲜就结束。通过但不新鲜，原地再采 3 次，仍不新鲜报 `POST_PLACE_FRESH_OBSERVATION_UNAVAILABLE`
  （`joint_operation/post_place_explore.py:179-195`）。不通过才加探索视角，最多 `operation_post_place_views`（profile 3），排序只用相机投影（`:204-227`）。
- 箱子进地图的两条路见 5.6。探索器自己不写地图（`post_place_explore.py:1-5`）。

### 7.3 新鲜度与当前源

- `map_revision` 只在格子变了时加一，`observed_revision` 每入一帧加一（`observer.cpp:196-197`）。
- validity 从 BUILDING 到 VALID 要有已知格，并且发布不超过 `validity_max_age_ms`（1000）（`validity.cpp:101-106`）。
- 执行期按“一次操作期间环境静止”的前提**不检查证据年龄**（`map_static_environment=True`，`operation_launch.py:176`；
  `src/luggage_mapping/luggage_mapping/evidence_age.py:14-15`）。
- 复核点：每段运动验证前后、原生验证里、每次探索移动（`joint_operation/motion.py:171`、`:199`、`revalidation.py:103-105`、
  `post_place_explore.py:129-133`）。
- 阈值是一格：任何一个活跃格从自由变成非自由就算 `new_blocked_cells`（`src/luggage_mapping/luggage_mapping/constraint_reuse.py:74-90`）。
- 被拒时报 `CURRENT_SOURCE_REFUSED`（`motion.py:172`）。源还可用时，重新采集并把后缀全部重新验证，
  最多 `operation_source_refresh_attempts`（profile 8）次；否则空载 `STOPPED`、持箱 `CARRY_FAULT`（`joint_operation/runtime.py:280-296`、`:343`）。
- `current_source_verdict.json` 由 `runtime_ports.py:309` 写，产品里没有读它的地方，只有离线分析用。

### 7.4 规划从地图读什么

- 取图顺序：`get_snapshot` → `read_cargo_geometry` → `read_surface` → `read_cells`（每页 65,536 格）→ `release_snapshot`
  （`luggage_mapping/observer.py:409-464`）。租约 5 s，同时最多 8 个、最多 2 个修订（`snapshot_repository.hpp:85`）。
- `planning_current`：重新取一张，比较原生碰撞内容；只改了 log-odds 的修订可以通过（`observer.py:590-607`）。
- Prepare 在请求的 `map_revision` 上取图，定稿时再对最新图（`prepare_node.py:421-426`、`:586-590`）。放置把 unknown 当阻塞。
- `query_freespace` 和 `wait_snapshot` 产品路径不调用，只有命令行工具和测试在用。

## 8. 规范与实现的差距

| 规范 | 实现 | 影响 |
|---|---|---|
| 逐点去畸变用关节正解，不用 IMU（`docs/architecture/motion_compensation.md:25-52`） | 没有实现。地图链只收 xyz，一帧一个 TF | 实机运动中入图不能用；仿真靠栅栏扫描是瞬时快门 |
| 补偿不能取代运动门，阈值可放宽但不可删（同文件 `:137-149`） | `operation_lidar_require_settled` 关掉后没有任何速度否决 | 这个开关的依据只在仿真成立。上实机前要补一个宽松的速度上限 |
| 仿真 `/joint_states` 50 Hz（同文件 `:33-34`） | 100 Hz（`elfin_controllers_sim.yaml:19`） | 文档过时 |
| 驱动不做自运动补偿，点云带逐点时间（同文件 `:73-97`） | 与官方源码一致，本次核对过 | 无 |
| 预处理器在有逐点去畸变之前不挂雷达（同文件 `:159-160`） | `enable_lidar_output: false`（`sensor_preprocessor.yaml:25`） | 一致 |
| 入场勘察的排序（`docs/architecture/observation_priors.md:40-61`） | 两个传感器模型都实现了 | 基准距离仍来自相机内参；没有可达性预检 |
| 自掩膜适配器（`docs/architecture/perception_architecture.md:222-246`） | 一致，填充为测距分辨率的一半 | 无 |
| 地图默认源 | 内建默认 `rgbd_lidar`，安装的 profile 是 `rgbd` | 与“只用雷达”的方向不一致，要改 profile |
| 链路快照 `docs/status/architecture/perception_to_planning_chain.md`（10-23） | 写的是旧的分段路线 | 现状以本文为准 |

## 9. 雷达专题

### 9.1 方向

用户 12-06 定：占据图只用雷达生成。原话要点：“时机很难融合，depth 太稠密还要考虑频率和错帧的问题。第一性原理就是雷达更好。
我不需要这么稠密的 depth。”相机仍负责箱子检出和尺寸测量。只雷达模式已经存在：`operation_o_sources: lidar`，
或 `--observation-sources lidar`。

### 9.2 仿真雷达与实机雷达

| | 仿真 `gpu_lidar` | 实机 Mid-360S |
|---|---|---|
| 扫描形态 | 360×32 固定栅栏，每帧 11,520 点 | 非重复扫描，约 2 万点每 0.1 s |
| 帧内时间 | 没有，整帧同一时刻 | 每点一个绝对时间，一帧跨度中位数 100 ms |
| 视场 | −7°…+52° | −7°…+52°（官方规格页） |
| 自运动畸变 | 没有 | 有，必须补偿 |
| IMU | 不模拟 | 内置，`/livox/imu` 约 193 Hz |

仿真雷达比实机稀得多。所以仿真里“只雷达”的差距会大于实机。

### 9.3 雷达入图的条件（现状）

- profile 选 `lidar` 或 `rgbd_lidar`。
- 门节点四项检查：帧名 `livox_frame`、有 xyz 字段、时间戳递增且在 1 s 内、静止门（`operation_lidar_require_settled`）。
- 自掩膜按采集时刻取到全部连杆的 TF，否则整帧拒绝。仿真里它去掉 13%–49% 的点。
- 观察者两级队列各 2 格，满了报 `QUEUE_FULL`。

### 9.4 V2：`rgbd_lidar`、相机 10 Hz、雷达运动中入图

证据 `docs/status/evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01/`，修订 `235a6ee9`，`ENTRY_SURVEY_COMPLETE`，勘察 46.4 s。

| 判据 | 结果 |
|---|---|
| 两个传感器 `QUEUE_FULL` 都为 0 | 未过。回执 1,163 条里雷达 129、相机 25 |
| 雷达 `ROBOT_NOT_SETTLED` 为 0 | 过。721 帧状态全是 `OBSERVED_LIDAR_XYZ` |
| 入图延迟 p99 小于 200 ms | 未过。雷达 p50 39 / p90 156 / p99 411 ms；相机 110 / 344 / 458 ms |
| 末图 unknown 不高于 12,000、全自由列不低于 6,700 | 未过。12,455 / 6,566（campaign02 10,786 / 6,800） |
| 最底层占据格只在立柱线上 | 过。第 0 层 4 格，与 campaign02 同一簇 |

- 运动中入图成立：722 个原始帧里 229 个拍摄时臂在动，221 个入图。campaign02 是 242 个里 7 个。
  第 1 个视角之后 V2 的 unknown 是 37,663，campaign02 是 55,596。
- 末图差在一个被拒的视角：`entry_d2_u1_v0` 以 556 比 555 的一格之差被选中，IK 无解，勘察少做了一个视角。
  此前 10 次勘察 40 个视角没有被拒过。丢帧不是原因：把全部 1,165 个已发布帧不带丢弃地离线回放，unknown 只降到 12,394；
  只回放已入图的 1,009 帧，末图与实录逐格相同。

### 9.5 丢帧的两条根因

1. **观察者库从静态变成了共享库。** `src/uld_occ_observer/CMakeLists.txt` 的 `add_library` 没写类型；
   `ament_cmake_ros` 在 `find_package` 阶段才把 `BUILD_SHARED_LIBS` 写进缓存，而它在 `add_library` 之后。
   全新构建目录第一次配置得到静态库，第二次就是 `-fPIC -shared`。`build.sh` 每次都带 `--cmake-force-configure`。
   生产安装里的 `.so` 出现在 12-04 19:29。同一批 810 帧：12-01 源码静态编译 54.9 ms（相机）/ 14.0 ms（雷达），
   HEAD 静态 55.6 / 14.2，HEAD 共享库 80.2 / 20.7。慢的全在射线收集阶段（相机无键帧 44.5 → 66.0 ms）。
   加 `-fno-semantic-interposition` 或 `-fvisibility=hidden` 回到 44.0–44.7 ms。影响 12-04 之后的全部运行。
2. **重视角的相机帧本身超过单线程预算。** 看进舱内的相机帧带约 45 万个自由键，静态库下也要 157 ms，10 Hz 就是单线程占满。
   V2 重视角那 16 s 积分线程占用最高 1.02，两个传感器都丢；静止段的 493 个雷达帧里 121 个被丢。
   按静态库速度折算：普通视角占用约 0.66，重视角约 1.0。**只用雷达后这条消失**：10 Hz × 16 ms，占用约 0.16。

另一代理的 GPU 作业全程在跑，同一夹具回放前后相差 1.01–1.02 倍，不是原因。

### 9.6 只雷达的图差在哪

同一录包按传感器回放（全部已发布帧）：

| 录包 | 两者：unknown / 全自由列 | 只雷达 | 只相机 |
|---|---|---|---|
| V2 勘察 | 12,394 / 6,583 | 29,256 / 4,437 | 16,279 / 5,874 |
| campaign02 勘察 | 10,786 / 6,802 | 131,737 / 0 | 11,368 / 6,607 |
| campaign02 整场：unknown | 10,781 | 130,683 | 11,368 |

- V2 里只雷达多出 16,862 格 unknown（融合图知道、只雷达不知道）。成片未见射线的占 97%，不是采样孔。
- 其中 85% 在同一处：门口一侧顶部，x < −0.145 m、z ≥ 1.73 m。该区域 41,580 格，只雷达 unknown 15,999，只相机 1,881，融合 1,874。
- 用每帧雷达位姿算这片格子的仰角：漏掉的格子里落在视场外的中位占比 98%，711 帧里最好的帧也只有 29% 在视场内。
  **是视场和腕部姿态的关系，密度再高也补不上，实机同样存在。**
- 只雷达的图把融合图里 891 个障碍格当成自由（+y 壁 475、+x 壁 184、门边立柱和导轨附近约 200），多是壁面相差一格。
- 雷达的独有贡献来自运动中的覆盖和另一个视点：V2 里 3,885 格只有雷达看到。
- 勘察打分用的传感器模型随 `integrated_sensors` 变（见 7.1）。V2 是 `rgbd_lidar`，相机和雷达两个模型取并集，
  门顶那片被相机模型算作可见，勘察没有为雷达另选视角。只用雷达运行时只用雷达模型，选出的视角可能不同，但没有跑过。
  更正：我 12-07 白天在状态文档里写“勘察用的是相机模型”，不对。

### 9.7 运动中入图的价值与误差预算

- V2 同一段轨迹、同一批帧：雷达 711 帧全入，unknown 29,256；只留静止时拍的 482 帧，unknown 210,442。相差 7.2 倍。
- V2 勘察运动时最大关节速度约 0.31 rad/s。实机一帧 100 ms 内位移约 2.5 cm（0.8 m 力臂），转动 0.031 rad（1.5 m 处 4.7 cm），
  都超过一格。规则是一次命中即占据，不去畸变会把墙抹厚 1–2 格。

### 9.8 去畸变

**消息格式**（按官方驱动的发布源码核对，行号指 `Livox-SDK/livox_ros_driver2` 仓库的 `src/lddc.cpp`）

| | PointCloud2，`xfer_format: 0`，现场用的 | CustomMsg，`xfer_format: 1` |
|---|---|---|
| 点字段 | x、y、z、intensity（float32，字节 0/4/8/12），tag（uint8，16），line（uint8，17），timestamp（float64，18） | `offset_time` uint32，x、y、z float32，reflectivity、tag、line uint8 |
| 步长 | 26 字节 | 每点 18 字节 |
| 帧首时间 | `header.stamp` | `header.stamp`，等于 `timebase` |
| 逐点时间 | `timestamp`，该点的绝对纳秒（`lddc.cpp:328`） | `offset_time`，相对 `timebase` 的纳秒（`lddc.cpp:395`） |

两种格式的时间信息等价。现场配置不用改就能去畸变。

**还需要的数据**

1. 每个点时刻的雷达位姿。`/joint_states` 要带准确时间戳、不少于 100 Hz，加上基座到 `livox_frame` 的运动链。
2. 雷达到主机的时钟偏移。PTPv2 下主机是主时钟、雷达是从时钟。不做 PTP 就要实测，而且会随晶振温漂累积
   （50 ppm 一分钟 3 ms，按 0.31 rad/s 是 0.93 mrad，1.5 m 处 1.4 mm）。配置备份里没有对时项，上机先看驱动报的同步类型。
3. 每帧一个参考时刻。把所有点变换到帧尾时刻的雷达系，再把帧尾的 TF 交给观察者，观察者的接口不用动。

点的顺序无关。扫描机制也不需要：按逐点时间加位姿插值，与点在空间里怎么分布无关。

**计算量**（12-07 在开发机上实测，合成帧：2 万点、100 ms、两个关节 0.31 和 0.2 rad/s；脚本 `/tmp/box4/deskew_bench.py`，易失）

| 做法 | 一帧 | 10 Hz 下占一个核 |
|---|---|---|
| 每个点查一次 tf2 | 213 ms | 2.1，跟不上 |
| 逐点 Python 循环，位姿已预算好 | 23.9 ms | 0.24 |
| 同上，开 8 个线程 | 27.8 ms | 0.28，更慢 |
| 位姿按 1 ms 一桶、每帧约 100 个，逐点只做一次矩阵乘 | 1.63 ms | 0.016 |

1 ms 一桶的最大误差 1.4 mm；10 ms 一桶 14.8 mm，太粗。Python 线程受 GIL 限制，逐点循环开线程不提速。
位姿是时间的函数，不必逐点算，向量化之后不需要多线程。Orin 上没测。

**官方接口**

驱动和 SDK2 本身不做去畸变。官网 SDK 页 Lidar Tools 里的 Point Cloud Undistortion 指向 `Livox-SDK/livox_cloud_undistortion`，
是 ROS1 的参考实现：输入旧一代驱动的 CustomMsg 和 `/livox/imu`，`ImuProcess::UndistortPcl(点云, dt_be, Tbe)` 把每个点按相对时间
在帧头、帧尾两个位姿之间线性插值后变换到帧尾；不给 `Tbe` 时用陀螺积分，只补旋转。2021-12 建立，2023-05 最后一次推送，没有许可证文件。
做法可以照搬，`Tbe` 和帧内插值换成关节正解得到的位姿。规范早就这么定（`motion_compensation.md`），只是没有实现。

### 9.9 架构：三个进程、两跳

| 进程 | 语言 | 做什么 |
|---|---|---|
| `observer_lidar` | Python，91 行 | 查帧名、时间戳、新鲜度、静止门；可选结构标定标签；发状态串 |
| `observer_self_mask` | C++，251 行 | 按 URDF 碰撞体去掉打到臂和载荷上的射线 |
| `uld_occ_observer` | C++ | 记账、查 TF、建图 |

- 为什么这样分：观察者核心是 10-26 按“独立的地图写入者”写的，只认处理好的点云加帧名和时间戳，不碰传感器策略和机器人几何。
  11-12 接雷达时照搬了相机的接法。每一跳都有状态话题，`scripts/production/lidar_evidence.py` 靠 raw、unmasked、masked、receipts
  四路来判雷达是否真的入图。
- 这个理由现在只成立一半。门节点的检查有重复：帧名观察者自己也查，时间戳重复由账本查。剩下的新鲜度和静止门只有 30 行。
  静止门在运动中入图模式下已经关掉。代价是每帧点云多过两次 DDS，多两个进程的调度和队列。
- 建议：撤掉 Python 门节点，让 C++ 自掩膜节点直接订阅 `/livox/lidar`，把门的三项检查和去畸变都放进去。它已经有机器人模型，
  查关节正解最顺手。观察者保持只做地图写入。不建议再开第四个进程。
- 要跟着动的：状态话题的三个订阅方（`lidar_evidence.py`、`simulation.py` 的录制清单、`joint_operation_sim_driver.py`）；
  Python 单测换成 C++ 测试；没启用的结构端点标注要决定移植还是删掉。
- **12-07 实测更正。** 按包内时间戳把雷达帧拆成三跳，四次运行里 Python 这一跳的 p99 不超过 1 ms，
  “少一跳”对延迟没有帮助。尾延迟在 C++ 自掩膜节点：它是单线程执行器，雷达帧排在相机帧后面，
  前面排 0、1、2 条相机输出时这一跳的中位数是 5、56、116 ms；纯雷达模式下相机深度链路仍在运行，而地图不消费它的输出。
  合并节点的理由只剩去畸变需要机器人模型。先在纯雷达模式下停掉相机那一路、再重测延迟，是推断，待对照实验。
  来源 `LIDAR_ONLY_PROGRESS_REVIEW_20261207.md` §3.1。
  （对照实验已做，结果见 9.11：停掉后这一跳的 p99 从 176.9 ms 降到 43–45 ms。）

### 9.10 实机只用雷达还差什么

1. 去畸变的实现（见 9.8）。
2. 一份臂在动时的真机录包，含 `/livox/lidar` 和 `/joint_states`。九月的示教器包和它的解码归档已经不在开发机上。
3. 雷达与主机的时钟对齐。
4. 一个宽松的速度否决。规范要求运动门不可删，现在的开关关掉后没有任何否决。
5. 接雷达前的启动检查：看一眼地板，算回波 z 的中位数与 `floor_z` 之差，不对就改描述文件。
6. 结构标定从未跑过。Diagnostic 52 的机制还在：成格需要“雷达持续命中、相机不清”同时成立；只用雷达后没有相机来清。

### 9.11 纯雷达仿真验证（12-07 下午）

三次运行都是 `operation_o_sources: lidar`、入场勘察 v2、`observed-only`，revision `c68754df1`，
profile `docs/status/evidence/five_box_mixed_closed_loop/20261207/input_profile_lidar_only.yaml`。

| 运行 | 内容 | GPU 上别人的任务 | 结果 | 入图 / 原始帧 | `QUEUE_FULL` | 延迟 p50 / p90 / p99 | 最大 | 末图 unknown / 全自由列 |
|---|---|---|---|---|---|---|---|---|
| `lidar_only_v2_depthskip_01` | 只勘察 | 有（启动时 81%） | `ENTRY_SURVEY_COMPLETE`，2 分 24 秒 | 1,095 / 1,101 | 0 | 19 / 45 / 64 ms | 189 ms | 9,582 / 6,810 |
| `lidar_only_v2_depthskip_02` | 只勘察 | 无 | `ENTRY_SURVEY_COMPLETE`，2 分 28 秒 | 1,082 / 1,088 | 0 | 19 / 43 / 60 ms | 410 ms | 7,623 / 6,917 |
| `lidar_only_t3_01` | 三箱 | 有（启动时 74%） | `INCOMPLETE`，11 分 36 秒 | 1,439 / 1,533 | 0 | 54 / 74 / 101 ms | 504 ms | 勘察末图 9,759 / 6,887 |

- V2 的五项判据两次都过：`QUEUE_FULL` 0，`ROBOT_NOT_SETTLED` 0，延迟 p99 低于 200 ms，末图 unknown 不高于 12,000、
  全自由列不低于 6,700，最底层占据格只有 +x 壁脚的 3 格（73,46）（73,47）（74,47）。
- 没入图的帧都有原因。只勘察两轮各有 6、5 帧是“吸盘状态切换未决”（载荷屏障，设计如此）；不带 GPU 任务那轮另有 1 帧
  原始帧没有过门节点（25.3 秒）。三箱那轮自掩膜拒绝 91 帧：88 帧的采集时间在仿真头 9.2 秒内（`livox_frame` 到 `elfin_base`
  的 TF 树还没连通，每帧等满 0.2 秒超时），3 帧是吸盘状态切换；另有启动头 7 帧原始帧发出时门节点还没起来，
  1 帧的回执没录到（104.6 秒，一个录包窗的末尾）。
- 超过 200 ms 的帧每轮 0–3 帧，全部紧挨录包分卷：录包进程重开文件时两路消息的接收时间被拉开，不是处理慢。
- GPU 共用任务对这条链没有可见影响，两次只勘察的 p99 是 64 和 60 ms。
- 停掉相机门节点前后的对照，看自掩膜这一跳：阶段 2 那轮（`obs_lidar_only_stage2_01`）p50 5 / p90 36.9 / p99 176.9 ms，
  972 帧里 79 帧超过 50 ms；停掉后两轮 p50 4 / p90 21–23 / p99 43–45 ms。9.9 的“待对照实验”有了结果。
- **三箱比只勘察多 35 ms，是相位。** 三箱那轮 `/tf` 的时间戳比雷达帧晚 30 ms（雷达 10 Hz、`/tf` 20 Hz，相位由启动顺序决定），
  自掩膜要等到采集时刻之后的第一个 TF 才能取连杆位形，每帧等 32 ms（p99 37.9）；只勘察两轮两者同相，等待为 0。
  处理本身约 6 ms。实机 `/joint_states` 约 100 Hz，这一项不超过 10 ms。
- 观察者每帧 `preparation_ms` 均值 11.1–11.8，`total_ms` 均值 16.4–17.1，与相机是否在跑无关。
- **三箱闭环（`lidar_only_t3_01`）。** 第 1 箱（carryon）在纯雷达下准备、执行、释放、落位全过。放后第一帧顶面覆盖率 0.448
  （213/475，判据 0.6），按雷达锥排序选了探索视角 `interior_probe_07`，之后 0.865。
- 36 次“当前地图源”检查里没有 `CURRENT_SOURCE_REFUSED`，也没有因新增占据格触发刷新：34 次地图与规划时相同；
  2 次不同并直接放行，一次在搬运中（新增 7 格、移除 21 格），一次在释放后（新增 576 格、移除 5,405 格）。
- 三箱那轮的雷达数字只覆盖两段录包：入场勘察（t ≤ 120 秒）和第 2 箱的失败窗（t = 600–653 秒）。第 1 箱的准备、搬运、
  放置过程没有录传感器窗，回执里的地图版本从勘察结束的 589 走到运行结束的 1260。
- 第 2 箱（standard）在取件位 30 秒内没有观测：失败帧 `yolo=[]`、`DETECT_NO_CLOUD`。同一帧离线用同一个模型复现，
  最高置信度 0.176（阈值 0.2；那是整块台面的大框，贴着箱子的框是 0.094）。这是问题 12 记录的遗留（YOLO 完全无检出）
  第一次在线上出现，在相机链路，与雷达无关。当晚 Stage 3 的 G3-C 三箱（C++ 前端构建 `build_stage3_02`）在同一处复现，
  箱子的框 0.062；详见状态文档问题 12 的 12-07 晚补充。
- 五箱（V4）没有启动。

### 9.12 纯雷达图与之前的图：同口径对比与壁面孔的成因（12-07）

四张图在 `docs/status/evidence/lidar_progress_review/20261207/claude_viz/`，每张配同名 JSON，画图脚本在同目录，取数脚本在 `extract/`：
`map_compare_sections.png`（俯视 + x = −0.435 m 的 y–z 剖面）、`map_compare_3d.png`（三张图各四个视角，体素按真实比例）、
`wall_holes_face.png`（+y 侧壁表面层）、`wall_holes_mechanism.png`（成因）。

同一口径：网格 75×99×74、0.02 m，容器系；“结构格”= 6 张勘察末图里至少 3 张为占据的 4,875 格；门顶 = x < −0.145 m、z ≥ 1.73 m；
低处 = z < 0.89 m（不含门顶）。

| 图 | 来源 | unknown | 全自由列 / 7,425 | 门顶 unknown | 低处 unknown | x > 0.25 m 的 unknown | 结构格标为占据 | 结构格标为自由 | 占据格 |
|---|---|---|---|---|---|---|---|---|---|
| A 只相机，固定一个视角 | 12-05 `n5_declared_06` 首图（生产线） | 106,000 | 3,144 | 8,764 | 48,880 | 13,855 | 877（18%） | 531 | 944 |
| C 相机 + 雷达，勘察 v2 | 12-06 `obs_lidar_10hz_01` 末图 | 12,455 | 6,566 | 1,874 | 2,409 | 1,490 | 4,611（95%） | 122 | 4,786 |
| D 只雷达，勘察 v2，无翻转视角 | 12-07 `obs_lidar_only_static_01` 末图 | 32,608 | 5,015 | 14,828 | 3,229 | 1,674 | 3,775（77%） | 755 | 3,829 |
| E 只雷达，勘察 v2，含翻转视角 | 12-07 `lidar_only_v2_depthskip_02` 末图 | 7,623 | 6,917 | 1,111 | 454 | 1,453 | 4,381（90%） | 486 | 4,606 |

- **unknown 在哪。** A 在门顶区以外有 97,236 格 unknown，其中 90,992（91%）在 +y 半边，沿 x 全长都有，是那一个固定视角看不到的一侧。
  C 是 10,581、E 是 6,512，全部在 +y 半边，集中在靠门一段（x < −0.3 m：C 7,544、E 3,562）和 z 0.89–1.73 m 之间（C 7,541、E 5,419），
  即舱门 +y 门沿的后上方。x > 0.25 m 的残留，四张勘察 v2 图（campaign02 1,480、C、D、E）都在 1,450–1,680 之间，与传感器无关。
- **结构格被标成自由（墙“薄了一格”）。** C 122，D 755，E 486。E 按面拆开：+y 侧壁表面层 242、+x 端（x ≥ 0.715 m）99、
  门边立柱和导轨等 119、门侧 22；C 对应 33、29、56、4。
- 这不是受控对比：C 早于翻转视角进勘察池，勘察时长也不同（39 秒对 72 秒）。同一批帧按传感器回放的受控对比见 9.6。

**孔在 +y 侧壁的表面层，不在远端。** 我 12-07 口头回答“纯雷达图和之前的图有什么区别”时说孔在远壁（x > 0.6 m），不对，以这里为准。

- +y 侧壁内表面在 y = 0.9697 m，落在第 97 层体素（y 0.955–0.975 m）里：体素内表面之前有 14.7 mm 空气、之后是 5.3 mm 墙。
  墙的范围（x −0.665…0.735 m、z 0.59–1.95 m）内这一层共 3,657 格：C 图 3,253 占据、33 自由；E 图 3,297 占据、232 自由。
- 远端（+x）的端板在 x = 0.7657 m，在图的 x 上限 0.755 之外。x ≥ 0.715 m 的回波点里雷达 88%、相机 91% 落在 0.755 以外，不进图，
  所以两种图到图边都是自由格，那里没有“墙”可缺。+x 端被标自由的 99 格（C 29）是法兰和导轨，机制没有单独复算。

成因，按观察者自己的更新规则逐帧复算（第 6 节），3,657 格的末状态全部与图一致：

1. 一帧雷达落在壁面上的端点是稀疏点阵：沿 x 间隔中位 40 mm、沿 z 中位 80 mm。整场里打到这一层端点最多的一帧（t = 63.7 秒，537 个端点）
   在 z 0.95–1.55 m 的 2,070 格窗口里也只打到 242 格。
2. 斜着打到邻格端点的射线，会穿过本格表面前的那 14.7 mm 空气：一帧里 130 条射线打到 130 格，另有 12 格被穿过而没有端点
   （入射角中位 62°，距离约 2.22 m）。这一帧里被穿过的格记一次“穿过”。
3. 有端点记 +0.847，被穿过记 −0.405，每帧结束截到 [−2.0, +3.511]（`occupancy_grid.cpp` 的 `applyKey`）。
   +3.511 只够抵 9 帧穿过，之前的命中再多也一样。
4. 孔格在“摸到它”的帧里拿到端点的比例中位 0.36（占据格 0.67，相机 + 雷达图里的壁面格 1.0：相机摸到一次必有一个端点）；
   最长连续“摸到却没有端点”的游程中位 20 帧（占据格 3 帧）。相机 + 雷达图的 33 个孔里 27 个是相机从没打到的格。
5. 232 个孔每一格都被端点打到过（没有“从没命中”的），是被后来的穿过帧翻回去的。

- 适用范围：这是仿真 `gpu_lidar` 固定栅栏的结果，波束图案逐帧相同，臂的位形变化慢。实机 Mid-360 是非重复扫描，
  图案逐帧不同，孔应当少得多，**未验证**。
- 孔对规划的影响**未验证**：碰撞检查另有 0.02 m 余量，容器外形由场景模型约束。
- 可能的改法都属于观察者（C++）改动，未动、待定向：被穿过而没有端点的帧不记；对已有命中的格降低穿过的权重；
  端点落在图外时在图边记命中。

## 10. 问题清单

| # | 问题 | 状态 | 入口 |
|---|---|---|---|
| 1 | standard 箱观测间歇被拒 | 已修 `626a708e`；遗留（YOLO 完全无检出）12-07 在线上出现一次，未改 | 本文 4.2、9.11；状态文档问题 12 |
| 2 | 地板回波假支撑，Diagnostic 52 | 机制还在。当前渲染器下中位数在面下约 1 mm，个别单束回波高出 0.16–0.60 mm。雷达因此被 profile 隔离 | 状态文档问题 6 |
| 3 | 雷达被隔离在地图外 | 未改。与只用雷达的方向冲突 | 状态文档问题 5 |
| 4 | 观察者库共享化回退 | 已由 `55b09d9f` 修回静态 | 本文 9.5；状态文档问题 13 |
| 5 | 重视角相机帧超单线程 | 已定位。只用雷达后消失 | 本文 9.5 |
| 6 | 相机端点去重 | 已验证不等价，不启用 | 状态文档 V1a |
| 7 | 勘察视角没有可达性预检 | 未改 | 状态文档问题 14 |
| 8 | 只雷达的门顶盲区 | 未改，实机同样存在 | 本文 9.6 |
| 9 | 去畸变未实现 | 未改 | 本文 9.8 |
| 10 | 时钟对齐、可用的关节录包、真机包不在本机 | 未做 | 本文 3.3、9.8、9.10 |
| 11 | 远侧 unknown，单视角配方下 106,000 格 | 换回 `rgbd_lidar` 加勘察 v2 可降到约 1.08 万，待定 | 状态文档问题 4 |
| 12 | 已放箱顶面被侵蚀，38 个顶格加 21 个侧格翻到 −2.0 | 机制不明 | 状态文档 `rgbd_lidar` 问题 e |
| 13 | 尺寸低估，只量顶面，长边是真实尺寸的 90% | 产品模式未改 | 状态文档问题 9 |
| 14 | 等 TF：`/tf` 比雷达帧晚到时，自掩膜每帧先等采集时刻之后的第一个 TF（三箱那轮 32 ms） | 机制固有；实机取决于 `/joint_states` 频率，约 100 Hz 时不超过 10 ms | 本文 9.11 |
| 15 | 只雷达图把壁面格标成自由：+y 侧壁表面层 232 / 3,657（相机 + 雷达 33），结构格共 486（融合 122） | 成因已定位（稀疏点阵 + 斜穿记穿过 + 每帧截到 +3.51），逐帧模型 3,657 / 3,657 复现；未改，实机未验证，对规划的影响未验证 | 本文 9.12 |

## 11. 待决策

1. 观察者库的构建修法：已由 `55b09d9f` 修回静态库，这一项关闭。
2. 只用雷达的 V2：已跑两次，五项判据都过（9.11），这一项关闭。
3. 是否撤掉 Python 雷达门节点，并入自掩膜节点。
4. 勘察：是否加可达性预检；只用雷达时基准距离和候选池要不要为雷达重设。
5. 实机去畸变：先要一份臂在动的真机录包，包在哪里。
6. 纯雷达三箱已跑：第 1 箱全过，第 2 箱被相机侧的箱子观测拒绝（9.11）。重跑、先修检出、还是直接跑五箱，见状态文档待决策第 9 项。
7. 只雷达图的壁面孔要不要处理（9.12）：三种改法都在观察者 C++ 里，先要一份真机录包看实机有没有同样的孔，再决定。

## 12. 证据与复现

- V2：`docs/status/evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01/`。`lidar_evidence.json` 有回执计数和各版地图；
  `sensor_window/` 是传感器窗录包，话题清单见 `manifest.json` 的 `bag_command`；`runtime/map_owner/*/observer.yaml`、`geometry.yaml` 是地图配置。
- 配方与构建：同目录上一级的 `input_profile.yaml`、`build_lidar_01/`。
- 对照：`docs/status/evidence/search_budget_campaign/20261201/live_runs/campaign02/`。
- V2 的入口：`scripts/production/simulation.py --start --entry-survey-only --entry-survey-config scripts/production/config/entry_survey_v2.json
  --map-initialization observed-only --observation-sources rgbd_lidar --profile-config <input_profile.yaml> --evidence <新目录>`。
  启动文件收到的是 `operation_o_sources:=rgbd_lidar`（`manifest.json` 的 `launch_command`）。
- 纯雷达（9.11）：`docs/status/evidence/five_box_mixed_closed_loop/20261207/` 下的 `lidar_only_v2_depthskip_01`、`lidar_only_v2_depthskip_02`、
  `lidar_only_t3_01`，profile `input_profile_lidar_only.yaml`，构建 `build_lidar_only_depthskip_01`。
  入口同上，把 `--observation-sources` 换成 `lidar`；三箱把 `--entry-survey-only` 换成 `--three-box`，
  加 `--case-disk-limit-gib 128 --campaign-disk-limit-gib 384 --boundary-resource-stop`。
  三箱那轮的传感器窗只录了入场勘察和失败窗，第 1 箱的过程在 `runtime/execution/*/` 里（`NNNNN_current_source_verdict.json.gz` 等）。
- 图对比与壁面孔（9.12）：`docs/status/evidence/lidar_progress_review/20261207/claude_viz/`。三张 npz 是图的输入
  （`map_states.npz` 五张末图、`structure_reference.npz`、`wall_accounting.npz` 逐格命中 / 穿过帧数），`render_*.py` 从它们出图，
  `/usr/bin/python3 render_map_compare.py` 等三条命令可重跑；`extract/` 是从证据取数的脚本，按 12-07 当时的路径写死
  （读 `/tmp/box4/review_check/maps/` 里复核工具解码的末图和各运行的 `sensor_window/*.db3`），换机器要改路径。
  相机一侧的逐格计数用的是每三帧取一（152 帧）。
- 跑之前确认没有别的仿真在跑；仿真跑着时不要在它的 `--evidence` 父目录下新建条目。
- 离线工具在 `/tmp/box4/`，易失：`replay_frames.cpp` 与各变体（按传感器回放、计时）、`sensor_cmp.py`、`deskew_bench.py`。

## 13. 外部来源

- 驱动发布源码 `livox_ros_driver2/src/lddc.cpp`，`InitPointcloud2MsgHeader` 262–296 行，`InitPointcloud2Msg` 298–333 行，
  `InitCustomMsg` 354–382 行，`FillPointsToCustomMsg` 384–399 行：<https://github.com/Livox-SDK/livox_ros_driver2/blob/master/src/lddc.cpp>
- 消息定义：<https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomMsg.msg>、
  <https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomPoint.msg>
- 驱动 README：<https://github.com/Livox-SDK/livox_ros_driver2>
- Mid-360S 规格：<https://www.livoxtech.com/mid-360s/specs>
- Mid-360 对时方式：<https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/mid360.html>
- 对时操作：<https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html>
- SDK2 扫描模式枚举：<https://github.com/Livox-SDK/Livox-SDK2/blob/master/include/livox_lidar_def.h>
- 官方去畸变参考实现：<https://github.com/Livox-SDK/livox_cloud_undistortion>
- FAST-LIO 逐点补偿：<https://github.com/hku-mars/FAST_LIO>
