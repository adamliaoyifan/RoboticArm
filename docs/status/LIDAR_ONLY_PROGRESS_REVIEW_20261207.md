# 纯雷达建图进展复核（2026-12-07）

- 复核对象：`LIDAR_ONLY_MAPPING_PROGRESS_20261207.md`（提交 `106e06c32`）及其工程日志 `docs/agents/eng/2026-12-07_1102_lidar-static-build-and-fov-survey.md`（`63ba409d0`）；代码提交 `55b09d9f`、`fb851066`。
- 复核人：`claude` / `glm-5.4[1m]`，2026-12-07 11:10–12:55（+08:00）。只读：仓库、安装树和各运行目录均未改动；复算产物另放在 `docs/status/evidence/lidar_progress_review/20261207/`。
- 方法：文档里的每个数字回到一手证据，包括 git 对象、源码、构建回执、运行目录里的 `lidar_evidence.json`、`sensor_window/*.db3` 的接收时间戳与回执、`driver/` 与 `runtime/prepare/` 的 CDR 分页。凡重算的数字都可用 §7 的一条命令复现。
- 标注约定：**观察**指直接从一手数据量得；**机制**指由源码确立；**推断**指尚未做对照实验。

## 1. 结论

1. 阶段 1、阶段 2 的状态和核心数字属实（§2）。
2. 有三处会误导后续决策（§3）：尾延迟归因、对照列的标签与比较口径、PTP 前提。第一处直接动摇阶段 3 第一项的立项理由。
3. 另有二十处口径问题（§4），都不改变结论方向。
4. 阶段 2 有两项改动没有任何运行级证据（§5）。

## 2. 复核属实

| 项 | 文档值 | 复核结果与出处 |
|---|---|---|
| 阶段 1 静态库 | 显式 `STATIC`，`check_install.py` 加三道校验 | `src/uld_occ_observer/CMakeLists.txt:14,29`；`scripts/production/check_install.py:296-306` |
| 安装现状 | `.a` 在位，无 core/io `.so` | `install/uld_occ_observer/lib/`：core 1,588,174 B、io 1,993,192 B；`readelf -d observer_node` 19 条 NEEDED，0 条指向 core/io |
| 安装检查 | 378/378 | 两份 `install.json` 各 378 项，`passed=true` |
| 构建耗时 | 14.9 s、10.4 s | 14.889 s、10.428 s，退出码 0 |
| `check_hot_path` | `clock_sites=4` | 证据目录无留痕；本次对当前目标文件只读重跑，`hot_path=pass clock_sites=4` |
| 定向单测 | 142/142，双树 | 重跑：安装前缀 118 + 24，源码树 118 + 24 |
| 运行代码等于提交 | 表中按提交归类 | 两次运行都先运行、后提交，回执修订号是父提交。构建回执 2,366 个源文件哈希、运行归档与提交逐一一致 |
| 阶段 2 代码 | 18 个翻转视角等四项 | diff 逐项核对；仅 `'lidar'` 启用时入池（`entry_view_intent.py:31-33`）；候选池 27 → 45 |
| 阶段 2 运行 | 见下 | `obs_lidar_only_stage2_01` 全部复现 |
| 阶段 1 基线 | 见下 | `obs_lidar_only_static_01` 全部复现 |
| 两次运行同配置 | — | `input_profile.yaml` 除运行目录外相同；勘察配置 sha256 相同 |
| 全仓最高全自由列 | 6,913 | 全证据树 76 个带图运行里最高，融合运行最高 6,816 |

阶段 2 运行的逐项复核值：

- 视角 4/4：`entry_d1_u2_v0`、`entry_flip_d2_u2_v2`、`entry_d2_u2_v1`、`entry_d2_u2_v0`，全部 `observed`。
- 末图 unknown 7,703；全自由列 6,913 / 7,425；门顶盲区 1,118；低处 448。
- 第 0 层占据 3 格，格索引 (73,46)、(73,47)、(74,47)，都在 +x 后壁底沿。
- 翻转视角单动作确认 46,588 格；第 2 视角结束时用了 35.9 s，unknown 9,350，门顶 1,494，全自由列 6,906。
- `preparation_ms` 均值 11.54（p50 11.07）；`total_ms` 均值 17.99（p50 15.98）。
- 端到端延迟 p50 / p90 / p99 为 22.0 / 60.0 / 217.9 ms，最高 539 ms。
- 971 条回执全部 `INTEGRATED`，`QUEUE_FULL` 0。

阶段 1 基线的逐项复核值：

- unknown 32,608；全自由列 5,015；门顶 14,828；低处 3,229。
- 2/4 视角；`entry_d0_u0_v0`、`entry_d0_u1_v0` 为 `INITIAL_OBSERVATION_IK_REFUSED:-31`。
- 704 条回执全部 `INTEGRATED`；`ROBOT_NOT_SETTLED` 0 / 709。
- `preparation_ms` 均值 13.75（p50 11.32）；`total_ms` 均值 21.20。
- 端到端 22.0 / 124.0 / 192.0 ms；第 0 层占据 2 格。

## 3. 需要更正（会影响决策）

### 3.1 尾延迟不在 Python 节点

文档 §1.4 和工程日志第 52–54 行称，14 个慢帧“延迟全部卡在 Python `observer_lidar_node.py` 这一跳”，阶段 3 据此要撤掉该节点。

**观察：Python 跳在四次运行里都不是瓶颈。** 按包内接收时间戳把雷达帧拆成三跳：

| 运行 | Python 跳 p50 / p99 / 最高 | 自掩膜跳 p50 / p90 / p99 / 最高 | 观察者跳 p50 / p99 / 最高 |
|---|---|---|---|
| `obs_lidar_only_static_01` | 1 / 1 / 1 ms | 5 / 80 / 159 / 183 ms | 17.5 / 64 / 360 ms |
| `obs_lidar_only_stage2_01` | 1 / 1 / 1 ms | 5 / 36.9 / 176.9 / 399 ms | 17 / 75.9 / 363 ms |
| 旧 V2 `obs_lidar_10hz_01` | 1 / 1 / 11 ms | 5 / 85 / 173 / 419 ms | 31 / 263.9 / 475 ms |
| `campaign02` | 0 / 1 / 247 ms | 5 / 108.2 / 171 / 347 ms | 52 / 145.3 / 500 ms |

Python 跳是 `/livox/lidar` 到 `lidar_points_unmasked`，自掩膜跳是 `lidar_points_unmasked` 到 `lidar_points`，观察者跳是 `lidar_points` 到回执。`campaign02` 里那一个 247 ms 的帧跨了录包分卷。

**观察：阶段 2 的 14 个慢帧分两类。**

- 8 帧是真实延迟（38.6、39.0、41.5、41.7、41.9、80.9、81.1、81.3 s）。四条消息在同一个分卷里，`/clock` 连续，端到端 201–224 ms，其中自掩膜跳 179–187 ms。
- 6 帧跨了录包分卷重启的空档（39.2、39.3、60.6、74.0、80.4、96.9 s），空档 130–398 ms。文档里的“最高 539 ms”和 p99 217.9 ms 被这 6 帧抬高。

**观察：自掩膜跳的时长随它前面排队的相机自掩膜输出条数增长。** 三次 12 月运行一致，阶段 2 运行如下：

| 该跳内处理的相机输出条数 | 帧数 | 自掩膜跳 p50 |
|---|---|---|
| 0 | 876 | 5 ms |
| 1 | 59 | 56 ms |
| 2 | 37 | 116 ms |

8 个真实慢帧前面都恰好排着 2 条。纯雷达运行里相机深度链路仍在运行，这次运行有 437 条相机自掩膜输出，而地图并不消费它们。

**机制：** `observer_self_mask_node.cpp:98-116` 给 optical 和 lidar 各建一条队列，但都由同一个单线程执行器（`:245` 的 `rclcpp::spin`）在订阅回调和同一个定时器里串行处理，一帧相机的 `maskContainment` 跑完才轮到雷达。`tf_wait_ms` 从雷达帧进入本节点队列算起（`observer_acquisition_queue.hpp:40,55,68-70`），雷达帧在执行器里排队的时间发生在入队之前。所以文档据以排除自掩膜节点的 `self_mask_tf_wait = 0 ms`，量不到这段等待。

**同一段里另外三处不准：**

- 慢帧分母是 971 而不是 977，有 6 帧没有回执。
- `obs_queue = 0 ms` 对 39.3 s 那一帧不成立，它的 `queue_ms` 是 38.2 ms。
- `obs_total` 实测 14.2–39.2 ms，不是 17–38 ms。

**对阶段 3 的影响：** 只撤 Python 节点达不到 p99 < 80 ms。先把雷达自掩膜与相机自掩膜隔离，或提速相机自掩膜，再重测，是推断，未做对照实验。验收用的 p99 还要剔除录包分卷的影响。

### 3.2 `campaign02` 不是“历史最佳融合图”，比较也不是受控对比

文档 §1.3 和 §3.2 表把 `campaign02` 称作历史最佳融合图，并写“较融合最佳再降 −28.6%”。

- `campaign02` 在 `search_budget_campaign/20261201/live_runs/campaign02`，是 12-01 的整场装箱运行。表里的 10,786 / 6,802 是它勘察结束、放箱前的图；整场末图是 4,620 / 6,384。
- 全证据树 74 个融合运行里，43 个的勘察末图 unknown 比 10,786 低，最低 10,440（`placement_efficiency/20261201/live_runs/baseline02`）；15 个的全自由列比 6,802 高，最高 6,816。`campaign02` 处于中位。
- 7,703 仍低于全部 74 个融合运行，6,913 仍是全部 76 个带图运行的最高值。“较融合最佳”按 10,440 算是 −26.2%。
- 比较的两侧不是同一套管线：

| 项 | `campaign02` | 阶段 2 运行 |
|---|---|---|
| 执行视角 | `entry_d1_u2_v1`、`baseline`、`entry_d2_u2_v1`、`entry_d2_u2_v2` | `entry_d1_u2_v0`、`entry_flip_d2_u2_v2`、`entry_d2_u2_v1`、`entry_d2_u2_v0` |
| 代码 | `e5ea87d0`，无翻转视角和碰撞预筛 | `fb851066` |
| 勘察时长 | 39.2 s | 72.1 s |
| 快照前自掩膜后的雷达云 | 356 帧，其中 29 帧被 `QUEUE_FULL` 丢弃 | 963 帧，0 丢弃 |

建议改写成：新勘察配方下，纯雷达勘察末图优于证据树内全部 74 个 `rgbd_lidar` 融合运行的勘察末图。不能读成“纯雷达优于融合”，融合运行没有拿到同样的新视角。

### 3.3 PTP 现场并未部署，补录规范另有两处落空

- 文档 §4 把“主机 `ptp4l`（PTPv2 Master）”列为时钟同步要求。仓库唯一的现状记录写的是相反事实：`docs/agents/archive/eng/2026-09-22_1448_ptp-capability.md:11-13`，本设备未启用 PTP，四台设备分在三个子网，单一 PTP 域不成立。阶段 4 的去畸变验收依赖时钟对齐，现实路径是表里的回退项。
- `/joint_states` ≥ 100 Hz 写成“必须传 `rate_hz:=100.0`”。`record_site.launch.py:208-283` 里这个参数只进 pendant 模式的 `cps_telemetry`；`real` 模式由执行器接管，参数不起作用。
- 规范要求 0.2–0.35 rad/s。`real` 模式的速度写死为 `default_velocity_deg: 30.0`、`max_velocity_deg: 60.0`（0.52、1.05 rad/s），没有对应的 launch 参数。
- `record_site.sh:101,125` 只认 `/opt/ros/jazzy`，是 ThinkPad 主机；文档没写补录在哪台机器上做。

## 4. 口径问题（数字对、表述不准）

| 位置 | 文档写法 | 实际 |
|---|---|---|
| §3.2 表 | `QUEUE_FULL` 0 / 971，100% 入图 | 971 / 977 原始帧，99.4%。5 帧在 0.002–0.4 s 被自掩膜整帧拒绝，1 帧末帧无回执 |
| §1.4 | 14 / 977 帧超过 200 ms | 14 / 971 |
| §1.4 | `obs_queue = 0 ms`，`obs_total = 17–38 ms` | 见 §3.1 |
| §1.2 | 收集均值由 20.7 ms 回到 11.5–13.8 ms，归阶段 1 | 11.54 来自阶段 2 运行，阶段 1 运行是 13.75。20.7 是离线回放基准，旧 V2 实录是 19.96 / 25.00 |
| §1.2 | `QUEUE_FULL` 降至 0，归静态库 | 同时切成了纯雷达源。`rgbd_lidar` 下静态库对丢帧的单独效果没有实跑 |
| §3.2 表 | `campaign02` 的 11.1 / 13.2 是均值 | 是中位数，真均值 11.77 / 14.46 |
| §3.2 表 | `campaign02` 门顶 1,874 | 归档图是 1,791。1,874 是旧 V2 融合末图的值 |
| §3.2 表 | 旧 V2 门顶 15,999 | 是“只按雷达回放”的反事实值，该运行真实融合末图是 1,874 |
| §3.2 表 | `campaign02` 丢帧 44 + 7、未静止 253、延迟 61 / 196 / 305 | 整场 578 s 口径，另两列是 70–98 s 勘察段口径。限到快照前，雷达是 29 / 356 |
| §3.2 表头 | `campaign02`“末图” | 是勘察末图；整场末图 4,620 / 6,384 |
| §1.3 | `container_aim_utils.py:34-35` 使 `livox_frame +Z` 朝下 | +Z 的方向定义在第 28–30 行，指向注视点。翻转是绕视线滚转 180°，让 +52° 一侧朝上 |
| §3.2 | 7,703 格 100% 落在 y > 0.398 的舱门 +y 实心墙后 | 44.1% 在门后 0.10 m 的楔形区；54.0% 是 +y 侧壁最外一层；1.9% 零散。46.0% 落在舱内可用空间。“主舱区零盲区”没有区域定义 |
| 文档头 | 基线文档修订 `fc480371` | 是该文档自述的写作时修订，文件由 `a3837e251` 入库 |
| §2.3 | 25 ms 切片 3.8 mm，单帧 30 / 15 mm，1 ms 桶 1.4 mm | 按 0.31 rad/s、0.8 m 力臂是 3.1、24.8 / 12.4 mm。1.4 mm 不由 1 ms 桶推出，同假设下是 0.12 ms |
| §2.2 | 仿真侧 `operation_launch.py` 直接复用，`deskew_enabled:=false` | `use_sim_time:=true` 和自掩膜 padding 0.005 属实。`deskew_enabled` 这个开关现在不存在 |
| §2.1、§2.3 | 雷达负载约 0.18 核，又写约 0.16 核 | 实测 `total_ms` 均值 17.99 ms，约 0.18 核 |
| §3.2 | 所有运行零残留进程 | 属实。权威记录是各 `manifest.json` 的 `residuals_after=[]`，残留扫描只枚举 Gazebo 和 bridge 进程 |
| §3.2 | 均为 `verdict: PASS` | 属实。PASS 的范围写明不含性能和可靠性门槛 |
| §3.2 | 4/4 视角零 IK 拒绝 | 被送原生 IK 的 4 个候选零拒绝。每轮另有 8 / 5 / 6 / 5 个候选局部细化未收敛、没有送 IK；第 4 视角只确认 10 格 |
| §6 | 证据索引 | 没有列 `campaign02` 和旧 V2 两列的出处目录 |

文档 §1.3 的 IK 拒绝根因属实。阶段 2 的碰撞预筛记录里，`entry_d0_u0_v0`、`entry_d0_u1_v0` 标为 `mid360_mount_frame->pickup_platform`，`entry_d2_u1_v0` 标为 `elfin_link5->robot_pedestal`，正是三次运行里被拒的视角。

## 5. 尚无运行级验证

- `PostPlaceExplorer` 的雷达锥打分只有单测。两次运行都是 `--entry-survey-only`。
- `startup_view_intent` 的改动在两次运行里没有被调用，勘察-only 走的是另一条选视角路径。
- `runtime.py` 的参数透传没有任何测试导入它。
- 默认 `rgbd_lidar` 的放箱后打分也变了，并入雷达锥；3 箱、5 箱闭环没有重跑。“零地板假支撑”只在勘察段成立。
- 实机侧：去畸变、PTP、`hardware_packing_launch.py` 的纯雷达接线。后者现在把源写死为 `'rgbd'`（第 55、61–62 行），切换是改代码而不是改参数。
- 未核：Livox `tag` 位的语义，本机没有驱动源码；实机 IMU 193 Hz 只有文档记录；台高 0.86 m 只与场景模型一致。

## 6. 建议的后续动作（待定向）

1. 阶段 3 先处理自掩膜节点的队头阻塞并重测延迟，验收口径剔除录包分卷；撤 Python 节点作为顺带的清理，不作为降延迟手段。
2. 进展文档按 §3、§4 更正；对照列补上出处目录，并把“末图”统一成“勘察末图”。
3. 补录规范写明现实路径：无 PTP 时的回退做法、补录主机、`real` 模式下如何达到 0.2–0.35 rad/s。
4. 用阶段 2 代码重跑 3 箱或 5 箱闭环，覆盖放箱后打分的改动。
5. 延迟、ROI 阈值这类现在只能重算的数字，由生产脚本落盘。

## 7. 证据与复算

- 复算工具与输出：`docs/status/evidence/lidar_progress_review/20261207/`。
  - `recompute.sh` 一条命令重跑四次运行并做全仓排名，约 5 秒。
  - `review_recompute.py` 五个子命令：`scan`、`maps`、`summarize`、`followups`、`sweep`。
  - `recompute_output.txt` 是本次的完整输出。
  - `cache/`、`maps/` 是派生数据。24 张重建地图的 `states_sha256` 都与各自的 `lidar_evidence.json` 一致。
- 被复核的运行目录：
  - `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_only_static_01/`
  - `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_only_stage2_01/`
  - `docs/status/evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01/`
  - `docs/status/evidence/search_budget_campaign/20261201/live_runs/campaign02/`
- 源码出处：
  - `src/luggage_perception/scripts/observer_lidar_node.py`
  - `src/luggage_perception/src/observer_self_mask_node.cpp`
  - `src/luggage_gazebo/luggage_gazebo/operation_launch.py`
  - `src/uld_occ_observer/src/occupancy_grid.cpp`
  - `src/uld_occ_observer/src/observation_worker.cpp`
  - `deployment_ws/src/elfin_trajectory_executor/launch/record_site.launch.py`
  - `src/luggage_planning/luggage_planning/deploy/hardware_packing_launch.py`
- 全仓排名由 `sweep` 给出：76 个带图运行里全自由列最高 6,913；融合运行 74 个里 unknown 最低 10,440、全自由列最高 6,816。
- 复核过程：先由并行代理分 12 组追溯，17 个代理因账户速率限流失败；失败各组与全部关键数字由复核人用本地工具重算。代理结论与本文件不一致处，以本文件为准。

相关：`LIDAR_ONLY_MAPPING_PROGRESS_20261207.md`、`PERCEPTION_CHAIN_AND_LIDAR_20261207.md`、`FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md`。
