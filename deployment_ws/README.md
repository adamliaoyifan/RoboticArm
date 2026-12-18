# 实机代码 — Real-robot runtime (`deployment_ws`)

**实机代码 (site / real-cell).** This tree is not part of the Gazebo
simulation stack. Do not treat it as a replacement for
`src/luggage_perception` canonical preprocessor configs.

## S20 与 Orin 单机和双机验收

先看[启动配对速查](scripts/README.md)。在仓库根目录运行 `./deployment_ws/scripts/acceptance.sh` 可显示所有常用组合。

[实机验收手册](ACCEPTANCE.md) 包含一键启动、分机启动、只读规划检查和选题录制。
在 `deployment_ws` 下运行 `./scripts/acceptance.sh --help` 查看入口。只有规划主机发布关节状态，Orin 负责感知和 OCC 建图。

## 录制和回灌

### 常用命令

在本仓库的 `deployment_ws` 下运行。已有感知和规划节点时，下面的命令只订阅数据。一次运行一条，按 Ctrl+C 停止，等写盘完成再退出其他节点。

| 目的 | 命令 |
|---|---|
| 全部话题，含隐藏和后续发现的话题，写入 MCAP | `./scripts/record.sh all` |
| 跳过 D555 的 5 路不兼容编码，其余同上 | `./scripts/record.sh all --skip-invalid-d555` |
| 只录验收话题 | `./scripts/record.sh continuous --topics acceptance --storage mcap` |
| 查看最终命令，不录包 | `./scripts/record.sh all --dry-run` |
| 离线核对传感器 | `./scripts/record.sh check ~/robotarm_bags/包名` |

默认保存到 `~/robotarm_bags`，可用 `-o 父目录 -n 包名` 指定新目录。Attach 未设置 `ROS_DOMAIN_ID` 时使用 7，已有值优先。脚本会加载本仓库已构建的消息包。无需加载其他检出目录或临时脚本。全量命令缺少 MCAP 插件时会报错，显式加 `--storage sqlite3` 才切换格式。

Orin 的 `local`、`orin` 和 `sensors` 启动时按图像格式启用编码器。RGB8 保留原图、JPEG 和 Theora，两路 16UC1 深度保留原图和 compressedDepth。更新后需重启拥有相机的那组进程，重新开始录制即可用 `all`。复用已有感知时只重启规划端不会更新相机参数。

旧相机节点仍在运行时，可用 `--skip-invalid-d555` 避免录制触发不兼容编码。过滤只针对 `/camera/d555/` 下的以下路径。

- `color/image_raw/compressedDepth`
- `depth/image_rect_raw/compressed` 和 `depth/image_rect_raw/theora`
- `aligned_depth_to_color/image_hw/compressed` 和 `aligned_depth_to_color/image_raw/theora`

原图、彩色 JPEG、深度 compressedDepth 和隐藏的动作反馈仍在订阅范围内。其他订阅者也可能触发编码。用 `ros2 bag info` 查看每个话题的消息数。若持续出现 `Failure in topics discovery`，请停止录制，检查本仓库的消息包构建版本和发布端是否匹配。

### Humble 的 Action 反馈定义

系统版 rosbag2_storage_mcap 0.15.17 会把 `action/*_FeedbackMessage` 的定义留空。本仓的可选补丁从对应的 `.action` 文件生成反馈定义，保留原始话题、ROS 类型名和 CDR 数据。只影响新包。在 Orin 上从 `deployment_ws` 执行一次 `./scripts/recording/build_mcap_humble.sh`，该命令校验上游 0.15.17 源码压缩包，编译到本机 `build/` 目录。也可传入已下载的压缩包路径。

录制脚本在 Humble 0.15.17 下自动选择该构建。用 `ELFIN_SYSTEM_MCAP=1 ./scripts/record.sh all` 临时跳过。清理构建目录后需重新编译。回放端仍需匹配的 ROS 类型包，第三方工具对 Action 名称的支持各不相同。

离线验证需本仓及 MoveIt、RealSense、控制器的接口包和 Python 包 `mcap`、`rosbags==0.10.11`。加载工作区并执行 `source scripts/recording/mcap.bash` 后运行 `python3 scripts/recording/check_action_feedback.py "$(mktemp -d)/bag"`，应读回 7 种反馈。

### 菜单与兼容入口

旧命令 `record_all_topics.sh`、`record_site.sh` 和 `record_perception_case.sh` 分别转发到 `record.sh all`、`record.sh site` 和 `record.sh case`。旧全量入口未设置域时从 11 改为 7。需要域 11 时请显式设置 `ROS_DOMAIN_ID=11`。验收会话需要统一停止和状态管理时，使用 `./scripts/acceptance.sh record --topics all`，由同一录制脚本执行。

在 `deployment_ws` 运行 `./scripts/record.sh` 打开中文菜单，`./scripts/record.sh event` 直接选用急停窗口。
想先熟悉流程可用 `./scripts/record.sh --dry-run`。每一步都能按 `q` 取消，按 `b` 返回上一步。

1. 选择现场模式。默认 Attach 沿用当前 ROS 域，只订阅已有话题。Humble 下只能选 Attach。
   Jazzy 的 Pendant 和 Real 会询问本机是否发布关节状态。Real 会使能机械臂，Case 会启动执行器。
   这两种模式需要分别输入 `REAL` 或 `CASE` 确认。
2. 默认连续录制，按 Ctrl+C 停止。选 Event 保留急停前 10 秒和后 2 秒。Case 仅定时录制，默认 15 秒。
3. 默认选 Raw。输入 `d 3` 展开 Pick 的话题名、类型与 QoS，`e 3` 从 Pick 增减话题。
   Custom 从空白开始，输入空格分隔的编号切换，再按回车完成。按 `a` 查看高级包。
   驱动模式的 Raw、Pick、OCC 使用原生深度和点云。Event 只允许明确的话题列表。
4. Attach 连续录制选 All 后，确认页可按 `f` 切换 D555 过滤，默认不过滤。Attach 实录前采样约 2 秒，显示接收频率和按消息大小估计的写入量。All 只抽查 Raw。
   缺少所选核心传感器数据或 Event 触发源时按 `r` 重试。仅缺可选话题时须按 `y` 确认。
   按 `n` 改名、`m` 写备注、`d` 查详情。Case 可按 `t` 改时长。预演和待启动的驱动不做实时探测。

菜单连续录制优先用 MCAP，插件不可用时用 SQLite3。可通过 `--storage` 指定格式。
连续录制的备注保存在 bag 旁的 `<名称>.note.txt`，事件备注在会话目录的 `note.txt`，Case 沿用 `notes.yaml`。
预检只反映采样时段。录完仍需检查 bag，尤其是大图像和两路内参的计数。

自动化脚本可用 `./scripts/record.sh --help` 查看参数。显式命令跳过菜单和预检。
在 Orin 本机用 `continuous` 录制已有话题可以避免额外的跨机原图订阅。一次只选一个录制入口。

```bash
./scripts/record.sh continuous --topics raw --storage mcap -n run01
./scripts/record.sh check ~/robotarm_bags/run01
```

| 话题组 | 数据 |
|---|---|
| `raw` | 持续录制默认组。RGB 原图、两份 CameraInfo、Orin Zstd 深度和 LiDAR、IMU、两路时钟、TF、关节、故障及可用的任务和真空状态 |
| `native` | 同样的上下文，改录原生 Image 深度和 PointCloud2，适用于没有 Zstd 发布者的本仓 Orin 启动配置 |
| `native_occ` | 在 native 上增加滤后点云、状态、地图回执和有效性。用于 Orin 的 `--with-map` |
| `pick`、`occ` | 在 raw 上分别增加检测框及掩码，或滤后点云、状态和地图回执。录制器不会自动打开上游可选输出 |
| `motion`、`site`、`perception` | 保留关节运动、旧现场 JPEG/PNG 与 CustomMsg、原图加分割这三组选择 |
| `all` | 仅持续录制使用，包括隐藏话题，有重复流量 |

`raw` 订阅 `/camera/d555/color/image_raw`、`/camera/d555/aligned_depth_to_color/image_raw/zstd`
和 `/livox/lidar/zstd`，彩色与对齐深度均需同目录的 `camera_info`。两路 Zstd 是 Orin 已经发出的
`CompressedImage`，压缩发生在消息内部，与 MCAP 存储选项相互独立。录制器不配置 DDS。
`check` 离线检查这六路传感器输入的类型和非零计数，包括 IMU。
它也识别原生流及旧的 JPEG、PNG 和 CustomMsg。图像与对应内参数量不同时会告警，退出码保持不变。
两者可能发布频率不同，数量一致也可能同时缺帧。检查不验证时间对齐、TF 完整性、触发或丢帧。

急停窗口由 `event_recorder` 和 `estop_event_trigger` 配合写入，默认 SQLite3，可用
`--storage mcap`。本机须先构建 `elfin_trajectory_executor`，并加载同一 ROS 发行版的
`event_recorder`。在已有控制器状态发布者的 ROS 域中运行以下命令。

```bash
./scripts/record.sh event --mode attach --joints n --topics raw --storage mcap
```

`/elfin/robot_fault` 的急停位上升沿触发前 10 秒和后 2 秒的录制。启动不足 10 秒时历史较短。
`/elfin/joint_motion` 保留速度、加速度、jerk 和来源。attach 不生成这些信息。事件默认保存在
`~/robotarm_bags/events`，检查时传入包含 `metadata.yaml` 的具体事件目录。

### 兼容命令和实机边界

| 旧命令 | 统一入口 | 行为 |
|---|---|---|
| `record_site.sh [pendant 或 real]` | `record.sh site [pendant 或 real]` | 启动现场驱动，默认 pendant。real 会使能机械臂。已有 Livox 实例时退出 |
| `record_site.sh --attach` | `record.sh site --attach` | 只录制已有话题，默认 `native_occ`。可用 `--topics raw` 选择 Zstd |
| `record_all_topics.sh` | `record.sh continuous --topics all` | 旧命令保留默认域 11 |
| `record_perception_case.sh -n NAME` | `record.sh case -n NAME` | 启动静态采集图和执行器，保留时长、备注及索引，不下发拾取命令 |

静态采集默认使用 `PICKUP_MODE=continuous` 和 `perception` 话题组。
运行 `PICKUP_MODE=event ./scripts/record.sh case -n sample` 时，脚本会补录拾取窗口和检测帧，
等录制器订阅这两个话题和所选的核心输入后，请求一次 `/luggage_detector/detect_luggage`。
若录制结束时请求尚未成功，命令返回失败。到 `sample_logs` 查看订阅状态和请求日志。
此选项只用于 Case，和急停窗口录制相互独立。

`record_floor_box_pick.sh` 仍是单独的任务执行入口。用 `--dry-run` 核对录制命令，放在启动参数分隔符
`--` 前。事件预演会写 `recorder.yaml`。硬件驱动模式仍要求 Jazzy。

### 离线回灌

安装对应 ROS 发行版的 `rosbag2_storage_mcap` 及 Python `zstandard`。
`record.sh --storage mcap` 也能发现用户目录下的插件。用下面的命令单独回灌时，先加载工作区、
MCAP 插件与消息依赖。选用与现场隔离的空闲域，不能在实机控制域播放。

```bash
source install/local_setup.bash
source scripts/recording/mcap.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89
ros2 launch elfin_trajectory_executor replay_site.launch.py bag:="$HOME/robotarm_bags/run01" start_paused:=true
```

需要从第一帧开始对照时，使用上面的暂停启动。在同一个隔离域启动消费者，等 RGB、深度、两路内参、
LiDAR 的发布端和接收端建立连接，再从另一个已加载相同环境的终端恢复播放。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89 ros2 service call /rosbag2_player/resume rosbag2_interfaces/srv/Resume '{}'
```

省略 `start_paused` 时，Zstd 回放自动等待解码器发现输入后恢复。此时其他下游订阅者可能尚未就绪，
会错过开头数据。默认离线回灌为 Zstd 录制使用 `orin_replay_qos.yaml`，显式指定 `qos` 可覆盖。
现场采集和订阅继续沿用原有传感器 QoS。仅对同戳消息验证无损还原，传输完整性须单独检查。

回灌按每路有消息的类型选取一个来源，优先使用已有 Image 和 PointCloud2。Zstd 恢复原始数据、时间戳和点字段。
旧包使用 JPEG/PNG 解码及 CustomMsg 转换。算法消费回灌原图时使用 `use_sim_time:=true`
和原始图像输入配置。只订阅 JPEG/PNG 的旧配置不能直接消费 Zstd 录制。

## Existing site profiles

The site D555 launch (host-stamp JPEG/PNG) and
`src/luggage_perception/config/preprocessor_d555_live.yaml` are two
preprocessor setups. Live pick A/B is:

- **A** `preprocessor_d555_live.yaml` — motion gate on, pair 5 ms
- **B** `preprocessor_d555_site.yaml` — humble site thresholds, wall clock

Do not pass `preprocessor_d555_replay.yaml` into a live pick graph
(`use_sim_time` is true; bag replay only).

## Orin 感知与录制入口

本地 `master` 已整合感知与录制。工作站验证和双机待测项见[验收进度](../docs/status/perception_recording_20261212.md#计划进度)。

| 目标 | 入口 | 使用条件 |
|---|---|---|
| 持续录制已有传感器 | `./scripts/record.sh` 选择 Attach 和连续录制 | 仓内 Orin 默认原生流选 `native`，深度和点云都已发布 Zstd 时选 `raw` |
| 保留急停现场 | `./scripts/record.sh event` | Attach 依赖已有的 `/elfin/robot_fault`，保留上升沿前 10 秒、后 2 秒 |
| 复核一次吸附决策 | `pickup_mode:=event pickup_in_process:=true` | 模型在拾取请求窗口内推理，按请求 ID 和观测 ID 查[本地 Pick 记录](../docs/architecture/pickup_recording.md#local-pick-record) |

急停录制与事件驱动推理分别触发。传感器持续采集，保存本地 Pick 无需开启连续录包。

## Site runtime setup

The [archived Jazzy procedure for a CPU-only cell](../docs/archive/status/migration_gates/site_no_gpu_verify.md) excludes placement.
`hardware_pick.sh` defaults `semantic_device:=cpu` when `nvidia-smi` fails.
Mid-360 overlay is required: `./scripts/setup_livox_driver.sh` then `source livox_ws/env.sh`
(gitignored local build; `record_site.sh` / `hardware_pick.sh` refuse to start without it).

TCP execution for the real Elfin lives here, as a sibling colcon
workspace next to the luggage stack (`src/`). Build it from
`deployment_ws/` so site CPS/D555 nodes stay separate from simulation.

| Path | ROS | Build | Role |
|---|---|---|---|
| `src/elfin_trajectory_executor` | Humble or Jazzy | `colcon` | `FollowJointTrajectory` via Huayan CPS |
| `src/luggage_orin_bringup` | Humble | production build | Orin pickup and LiDAR map owner |

## Orin 本地 Pick 记录

在 Orin 上用 `./scripts/orin_perception.sh pickup_mode:=event pickup_in_process:=true`
启动事件驱动感知。这个组合默认在 `~/robotarm_bags/picks/` 按请求保存图像、内参、
掩码和感知返回的吸附位姿，不依赖常规 rosbag 订阅。加 `pickup_evidence_dir:=disabled`
可关闭。直接运行原命令仍是连续模式。详见[数据内容和校验方法](../src/luggage_perception/pickup_evidence.md)。

## Use one LiDAR map across two hosts

The default hardware profile starts its local map. For the two-host profile,
build both installations from the same revision. Use the same ROS domain,
clock, robot model, `scene_tf_config`, `cargo_map_resolution_m` and
`observer_config_file`. Match the file contents on both hosts.

1. On Orin, run `./scripts/orin_perception.sh --with-map` from `deployment_ws`.
   The launch starts the existing Mid-360 PointCloud2 driver. If the driver
   is already running, pass `start_livox:=false`. For calibrated structure
   filtering supply both `structure_calibration_file` and
   `structure_sensor_mount_id`. The launch derives the geometry hash from the scene.
2. On the planning host, add `map_owner:=external start_d555:=false start_perception:=false`
   to the hardware packing or pickup launch. Keep scene TF, joint states and
   the vacuum controller on this host. The controller must confirm the unloaded
   startup state before the map accepts scans. Readers check the owner identity
   on queries. Losing the connection never starts a fallback map.
3. To capture the running sensors and map receipts on Orin, source the same
   ROS environment. Run `./scripts/record_site.sh --attach -n CASE_NAME`.
   Ctrl+C stops only the recorder. The standalone `pendant` and `real`
   recording modes manage their own drivers. Keep them off the live graph.
   Replay historical Livox CustomMsg bags in a separate domain with
   `elfin_trajectory_executor replay_site.launch.py`.

For a local scan replay, launch `ros2 launch luggage_orin_bringup orin_mapping.launch.py start_livox:=false start_d555:=false start_perception:=false`.
Supply TF, joint states, the payload barrier and stamped PointCloud2 scans
on that domain. The map uses the same native frontend as hardware packing.

The procedure below targets a **Jazzy-only site host** (`/opt/ros/jazzy`),
not every machine using this repository. The main luggage workspace targets
Humble. Select the executor's supported ROS distribution for the actual host
and keep its shell/build overlay separate; do not source Humble and Jazzy
overlays in the same shell.

Site worksheet: copy [`config/site_vars.yaml.example`](config/site_vars.yaml.example)
to `config/site_vars.yaml` and fill measured IPs / geometry.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=7
# FollowJointTrajectory lives here; required on a Jazzy-only host:
#   sudo apt install ros-jazzy-control-msgs
cd deployment_ws
python3 scripts/check_site.py --init
python3 scripts/check_site.py          # Gate 0: NIC + ping
eval "$(python3 scripts/check_site.py --export)"
python3 scripts/check_gate1.py         # CPS import + TCP port
bash scripts/run_gate1_sim_handshake.sh  # 2° FJT + READY_FOR_NEXT, no Gazebo

colcon build --packages-select elfin_trajectory_executor
source install/setup.bash

# Real arm: no Gazebo. Only after ping succeeds and a person is on e-stop.
ros2 launch elfin_trajectory_executor jazzy_real.launch.py

# Other terminal, same ROS_DOMAIN_ID. Blocks until the arm finishes.
ros2 run elfin_trajectory_executor send_joint_trajectory --delta-deg 2 --and-back
```

Hardware TF (after Gate 1 `/joint_states` is live):

```bash
ros2 launch luggage_description scene_hardware.launch.py \
  scene_tf_config:=/abs/path/to/measured/scene_tf.yaml
```

Mid-360:

```bash
./scripts/setup_livox_driver.sh
source livox_ws/env.sh   # overlay + Livox-SDK2 rpath
python3 scripts/check_gate2.py
ros2 launch luggage_description mid360.launch.py \
  user_config_path:=/abs/path/to/MID360s_config.json
```

D435 + weights (Gate 3):

```bash
bash ../src/luggage_perception/scripts/download_yolo_world.sh
bash ../src/luggage_perception/scripts/setup_clip_vendor.sh
python3 scripts/check_gate3.py
ros2 launch luggage_perception realsense_d435.launch.py
ros2 run luggage_perception dump_camera_frames.py --out ~/robotarm_site_frames
```

`real.launch.py` is the same graph as `jazzy_real.launch.py`.

## Jazzy vs Humble

They conflict if mixed in one process or one DDS graph:

- This machine has no `/opt/ros/humble`. The luggage stack was written for
  Humble (Python 3.10, Gazebo Fortress). Jazzy is Python 3.12 and Harmonic.
- Do not `source /opt/ros/humble` then overlay Jazzy, or the reverse.
- Do not run `luggage_gazebo/sim_world.launch.py` on Jazzy expecting the
  Humble Fortress launch to work.
- Give the Humble Docker stack and this Jazzy executor **different
  `ROS_DOMAIN_ID`s** if both are up on the same LAN.
- The executor package itself is distro-light (`rclpy` + `control_msgs`)
  and is the Jazzy real-robot target. Full luggage closed-loop on Jazzy
  lives on `origin/ros2_jazzy` (`elfin_jazzy_ws`), not this launch.

## Execution handshake

The planner/test client **must wait for the FollowJointTrajectory result**.
That result is the only "you may start the next step" signal.

```text
client                         executor
  |-- send_goal -------------->|
  |<-- accepted ---------------|
  |<-- feedback (joints) ------|   (motion in progress)
  |<-- result SUCCEEDED -------|   ready_for_next
  |-- next goal -------------->|
```

| Channel | Type | Use |
|---|---|---|
| `/elfin_arm_controller/follow_joint_trajectory` | action | **Sequencing.** Next step only if status is SUCCEEDED and `error_code` is SUCCESSFUL. |
| `/trajectory_executor/events` | `std_msgs/String` JSON, transient-local | Observers. `ready_for_next` is true only on `"event":"succeeded"`. |
| `/trajectory_executor/status` | `idle` / `executing` / `error` | Debug. Do **not** sequence on `idle`. |
| `/joint_states` | 100 Hz | FK / RViz. Not a completion signal. |

`send_joint_trajectory` prints `READY_FOR_NEXT` only after a successful
result. Cancel, abort, timeout, or reject must not continue the pipeline.

Do not start Gazebo, `zero_joint_state_publisher`, or EtherCAT together
with this executor: they publish competing `/joint_states`.

## Site blockers on this host (2026-09-02)

`scripts/check_site.py` last report: `enp0s31f6` is DOWN, ICMP to
`192.168.0.10` fails, no D435 on USB, no NVIDIA GPU. TCP `192.168.0.10:10003`
answered once — treat that as untrusted until wired ping works. Do not send
the hardware 2° FJT until ping is green and someone is on the e-stop.

Livox needs a second NIC on `192.168.1.0/24` and the sensor serial suffix in
`MID360s_config.json`. YOLO/CLIP weights are on disk; semantic overlay uses
`device: cpu` until `nvidia-smi` works.

## Shared launch configuration lookup

`record_site.launch.py` and `overlay_livox_d555.launch.py` use
`elfin_trajectory_executor.site_config_paths`. Explicit `MID360_CONFIG` and
`SCENE_TF_CONFIG` are tried first, followed by the existing prefix/share
candidates and a source checkout discovered relative to the module.
No personal home-directory fallback is required; relocated site checkouts can
use the explicit environment variables.
