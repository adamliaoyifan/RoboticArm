# Orin 感知、录制和回灌验收

更新于 2026-12-12。**感知与录制整合版本 `58256892` 在独立 5 ms Gazebo 场景通过三箱闭环和带历史的回放。默认 10 ms 下两次放置复核未通过，仿真默认值未变。Orin 双机待测。**

## 先确认版本

| 检出版本 | 已有能力 | 使用边界 |
|---|---|---|
| 基线 `master` · `cf86dbb7` | RGB-D 拾取，默认联合任务用 LiDAR 更新 OCC | 连续感知，保留原录制脚本 |
| `feat/pick-local-record-20261212` · `b3e0417d` | 继承 `aa521339` 的首箱修复，支持事件推理、同进程传递、Orin 建图和本地 Pick 记录 | 仍需显式选择事件模式与同进程运行 |
| `feat/deployment-recorder-20261212` · `162bde61` | 统一 `record.sh`、连续及急停录制、消息预检、Zstd 回灌 | 录制器订阅已有输入，无法打开感知节点的可选输出 |
| 整合版本 `58256892` | 事件拾取、本地精确记录、统一录制菜单、仿真选帧审计和诊断历史 | 生产默认值保持不变，实机双机待测 |

两个功能分支均从上述基线分出。另有独立清理分支
`perf/nonplanning-perception-review-20261212`（`87b4b77c`），已验证运维脚本和部署常量清理、
OCC 测试去重、无界面仿真按需启动 `scene_viz`。本次整合不包含该分支。

下列命令在整合版本的 `deployment_ws` 下执行。
运行前加载对应版本的 ROS 环境和安装包。硬件启动与本地预演分开操作。

### 复核某一次 Pick

在 Orin 上执行以下命令会启动传感器和感知进程。若由 Orin 承担地图写入，
在脚本名后先加 `--with-map`，规划机配套使用外部地图。保持每台设备只有一个驱动。

```bash
./scripts/orin_perception.sh pickup_mode:=event pickup_in_process:=true publish_overlay:=false
```

相机持续采集。拾取请求打开推理窗口，窗口内允许处理多帧。该组合默认在
`~/robotarm_bags/picks/<批次>/` 保留选中帧和感知返回的全部吸附候选。
用 `pickup_evidence_dir:=disabled` 关闭。按 `pickup_observation` 日志中的
请求 ID 和观测 ID 查找，要求摘要校验成功、`success=true` 且 `status=saved`。
以下三个变量分别取批次目录、请求 ID 和观测 ID。

```bash
/usr/bin/python3 -m luggage_perception.pickup_evidence_store "$RUN_DIR" "$REQUEST_ID" --observation-id "$OBSERVATION_ID"
```

候选接触位姿使用返回的坐标系。要确认实际执行了哪个候选，另查规划和执行记录。
本地记录无需图像镜像。重新推理还需要匹配的场景、权重、TF 和关节上下文。
见[数据与请求约定](../architecture/pickup_recording.md)。

### 连续录制或保留急停窗口

用 `./scripts/record.sh --dry-run` 预演菜单。Humble 使用 Attach
订阅现有话题。预演跳过实时探测，事件预演会生成配置。正式启动菜单时，
Attach 采样约 2 秒。显式命令跳过交互预检。

| 已有话题 | 选择 | 适用场景 |
|---|---|---|
| `/camera/d555/aligned_depth_to_color/image_raw` 与 `/livox/lidar`，类型为 Image 和 PointCloud2 | `native` | 仓内 Orin 启动配置 |
| `/camera/d555/aligned_depth_to_color/image_raw/zstd` 与 `/livox/lidar/zstd`，类型均为 CompressedImage | `raw` | 现场已有两路 Zstd 发布者，Attach 菜单默认选此包 |

两组都含 RGB 原图、彩色和对齐深度各自的 CameraInfo、LiDAR IMU、关节、TF 与时钟等上下文。
`pick` 和 `occ` 在 `raw` 上增加相应的可选输出。原生输入配合建图时选 `native_occ`。
`record.sh event` 监听控制器急停上升沿，保留前 10 秒和后 2 秒。启动不足 10 秒时历史较短。
使用前需加载 `event_recorder` 和 `estop_event_trigger`。这里的 Event 与 YOLO 推理窗口独立。

```bash
./scripts/record.sh continuous --topics native --storage mcap -n run01
./scripts/record.sh check "$HOME/robotarm_bags/run01"
```

上例在已有原生输入的环境中连续录制，按 Ctrl+C 停止后再检查。检查会报告类型、非零计数及
图像和内参数量差异。要确认实际丢帧，需核对源序号或采集戳。回灌在隔离域内使用
`replay_site.launch.py`。对照首帧时设置 `start_paused:=true`，等解码器和下游消费者连接后再恢复。

### 旧录制命令如何选择话题

`record_site.sh --attach` 默认选 `native_occ`，包含原生图像、两份内参、点云、地图回执和有效性。
两路 Zstd 已发布时可显式传 `--topics raw`。普通 Attach 只订阅，不会发起拾取。
带驱动的静态采集 `record_perception_case.sh` 仍受站点环境约束。
设置 `PICKUP_MODE=event` 后，等录制器订阅拾取窗口和检测帧等所需话题，再发一次检测请求。

## 整合版本的验证范围

在 Ubuntu 22.04、ROS 2 Humble 和 RTX 5090 工作站验证。安装后选测部署、启动和 LiDAR
共 270 项，感知及相关回归 574 项，均通过。三张固定 LiDAR 地图各 4,667,127 格，
与基线逐格比对，差异均为 0。录制器在本地用合成消息验证，Attach 录到 21 路且未请求检测。
静态采集等待订阅建立后发出一次请求，检测帧和拾取窗口均入包。

### 三箱闭环与精确回放

独立 5 ms 场景使用同进程事件拾取、LiDAR 单源建图和实际观测初始化。
三次首次请求均成功，三箱均完成拾取、放置、地图复核和返回，跳过和故障均为 0。
正式结果为 `THREE_BOX_PASS`。物理与 LiDAR 审计均通过，取证完整，退出无残留。
本轮仿真使用生产仿真取证入口。统一录制菜单和急停窗口另行验证。

| 箱号 | 首次观察耗时 | 本地 RGB 与深度时差 | 吸附候选 | 放置后地图版本 |
|---|---:|---:|---:|---:|
| 1 | 3.708 秒 | 0 ms | 3 | 1766 |
| 2 | 1.293 秒 | 0 ms | 2 | 3220 |
| 3 | 1.163 秒 | 0 ms | 3 | 4796 |

第三箱的旁路窗口缺少选中的 RGB，使用本地 Pick 的同戳原图。仿真退出后，在隔离 ROS 域
重新调用检测服务。三组关节采样均早于图像 5 ms，回放保留这一时差。RGB、深度、两种掩码
和点云逐字节一致。三箱箱顶和 8 个吸附候选的排序与接触位姿一致。

单帧回放时，第二箱的中心和尺寸字段 `depth`、第三箱的中心和三维尺寸与原结果有差异。
用诊断记录的支撑面和箱体测量历史离线恢复观测窗口后，三箱检测结果各字段均一致，
回放结论为 `PASS_WITH_SUPPORT_HISTORY`。本地 Pick 单独保存时无法保证复现全部箱体尺寸。

### 默认场景的放置复核仍会失败

两次默认 10 ms 步长的仿真在放置复核时停止。`3a6100fa` 的第二箱和 `58256892` 的
第一箱在落地后分别倾斜约 6.43° 和 6.69°。最后一次复核时，475 个采样点中分别有 167
和 178 个满足预期高度，低于要求的 285 个。两次均为 `INCOMPLETE`，都保留了失败记录。

用原箱体碰撞网格、货舱和归档中接近释放时的位姿单独做落箱对照。每个初始姿态和步长各运行
25 秒仿真时间，取第 5 秒起横滚角和俯仰角的最大绝对值。实验不加载机械臂、感知和规划。

| 初始姿态 | 10 ms | 5 ms |
|---|---:|---:|
| 首次停止时的第二箱 | 6.45° | 0.27° |
| 再次停止时的第一箱 | 6.70° | 0.31° |
| 首轮已通过的第一箱 | 0.34° | 0.48° |

在 5 ms 完整仿真中，第三箱释放约 15 秒时曾倾斜 5.93°，随后恢复，末帧横滚角为 0.04°。
独立场景仅改动 `max_step_size`，保持场景几何、
运动控制、LiDAR 观测和验收阈值不变。单次闭环无法估计成功率或性能差异。

## 整合前的验证范围

| 版本与工作负载 | 直接观测 | 结论边界 |
|---|---|---|
| `d50d5143`，工作站事件推理 | 空闲 3 × 60 秒，推理增量均为 0。同进程关闭镜像后，8 路中间产物的发布端和生产订阅端从 8/12 降至 0/0 | 尚未测 Orin 与规划机网卡流量 |
| `aa521339`，修复合进程启动参数覆盖顺序 | 三箱首次请求均成功，分别耗时 2.704、1.092、0.995 秒。物理放置 3/3、跳过 0、故障 0，LiDAR 及物理审计通过 | 首箱被动 RGB 早 130 ms，超过 67 ms 窗口。正式结果仍为 `INCOMPLETE` |
| `aa521339`，固定输入建图 | 3 次 LiDAR 快照，每次 4,667,127 格，与基线差异均为 0 | 拾取并发下的现场负载仍待测 |
| `4687e06f`，与 `b3e0417d` 运行代码一致 | 三箱本地记录的 RGB、深度和两种掩码与归档逐字节一致。补入原 TF 和关节后再调服务，8 个候选的编号、排名和接触位姿一致。断深度时未继承上一箱结果 | 归档重发，使用仿真共用内参。这次验证只覆盖归档重发 |
| 同版写入测试 | 3 次预热后测 30 次，9 路约 1.96 MB/次。提交 p95 为 0.212 ms，含后台写完 p95 为 2.884 ms | 工作站现成消息写入，不含推理、全流接收或断电持久性 |
| `162bde61`，Humble 本机终端及 MCAP | 包测试 201 项通过。末轮连续 RGB 观测到 225 个不同编号，事件 RGB、深度和深度内参各缺同一编号 166，IMU 缺 1 条 | 预热重复 0 号。早期另一次连续与事件各缺 3 帧 RGB，未证明长期稳定性 |

感知回归限定 CPU 范围后 480 项通过。此前一次吸附耗时 p95 为 26.52 ms，超过 25 ms。
同核交替复测原分支与候选各 3 组，每组 20 次，六组 p95 均低于 25 ms。该单项不能代替整机验收。

## 原计划第 3、4 项仍待完成

当前按用户安排保留原默认值。先做双机实测，之后再决定性能优化和代码精简。
普通录制允许偶发缺 1 帧，关键选帧必须能按身份精确取回。

### 3. 在 Orin 和规划机上测量

各入口冷启动 5 次，检查无重复驱动或地图写入者。
同热态、同输入做 100 对观测，比较 p50/p95。普通模式下用真实网卡和 DDS 发布端归因，
核对跨机图像、掩码、点云及原始 LiDAR 业务样本为 0。验证真实两路内参、Zstd 解码、
急停窗口、可视化与镜像话题的实际订阅者，以及空闲、推理和超时时 LiDAR 地图的一致性和延迟。

### 4. 复核耗时和代码量，再决定切换默认值

早期 `d50d5143` 三箱用时 1247.70 秒，
同轮 master 为 1079.44 秒，单次对照慢 15.59%。最大差异出现在第三箱执行阶段，
其中包含运动与轨迹校验，无法据此归因给 YOLO。该版生产实现和启动配置净增 1392 行。
对最终组合重测，要求整轮耗时、热态拾取 p50/p95、LiDAR 前端 p95 均不超过对照，
生产代码和启动配置合计净减少。旧入口和无用代码逐项确认后再删除。

独立清理分支的去重 OCC 测试已通过 26 项。历史几何夹具 `geometry_chamfer.yaml` 缺失，
该分支的全量 OCC 测试未能完成收集。旧的纯旁路取证路径未逐条验证点云文件，
仅看到完整标记不足以确认文件可读。

## 本机证据索引

下列路径相对主工作区的 `docs/status/evidence/`。大文件保存在本机，普通 Git 检出不包含它们。

| 内容 | 路径 |
|---|---|
| 运维脚本、OCC 和按需可视化 | `nonplanning_review/20261212_approved/RESULTS.md` |
| 对照、端点和代码量 | `orin_perception/20261212/RESULTS.md` |
| 整合版本的构建、回归和固定地图 | `orin_perception/20261212/integration/` 下的 `build_history/manifest.json`、`checks_history/` 和 `maps_history/comparison.json` |
| 5 ms 三箱、回放与最终布局 | `orin_perception/20261212/integration/physics5/` 下的 `checked.json`、`replay_final02/summary.json` 和 `visual/58256892/layout.html` |
| 默认步长两次停止与独立落箱对照 | `orin_perception/20261212/integration/` 下的 `live/event/`、`history/live/event/` 和 `drop/` |
| 首箱修复后的历史三箱结果 | `orin_perception/20261212/workspace_fix/live_aa521339/isolated/event/manifest.json` |
| 同戳消息、服务复现与写入开销 | `orin_perception/20261212/local_record/` 下的 `model02/checked.json`、`service01/summary.json` 和 `write_bench.json` |
| 录制回归与缺失序号 | `deployment_recorder/20261212/menu/` 下的 `README.md` 和 `coverage.txt` |
