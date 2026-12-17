# S20 与 Orin 单机和双机验收

在各主机的仓库根目录运行 [acceptance.sh](scripts/acceptance.sh)。规划主机连接 S20，只读采样并启动联合规划服务。Orin 采集 RGB-D、运行 YOLO-World 和 Mid-360 LiDAR 建图。**只有规划主机发布关节状态。** 录制可以在任一台主机单独启停。

启动前确认工具空载，现场标定与配置相符。不要同时运行现场执行器、其他 CPS 客户端、关节模拟器或回放。启动脚本不会上电、使能、下发运动、操作真空、声明空舱或发送规划请求。

## Orin 单机只读预览

| 启动端 | 负责节点 |
|---|---|
| 规划端 | CPS 只读关节反馈、场景、MoveIt 和联合规划 |
| 感知端 | D555、YOLO、Mid-360、自遮挡过滤和 OCC |

两种单机模式都由规划端加载 `scene_hardware.launch.py`，启动 `container_tf_publisher`、`robot_state_publisher` 和 `scene_assets`。请勿另开场景。默认模式同时拉起两端。`--plan-only` 只复用感知和 OCC，仍会启动场景。

Orin 建图入口将观测接收队列和融合等待队列各限制为一帧。过载时可能拒绝新帧，检查 `/uld_occ_observer/receipts` 的 `QUEUE_FULL`、`queue_ms` 和融合时间戳。更改队列后需重启建图，现有地图不会自动保留。

启动前可运行 `./deployment_ws/scripts/orin_plan.sh --preflight` 检查当前 ROS 域的发布者。复用模式加 `--plan-only`。预检不会连接 CPS 或启动驱动，也不能证明设备可用。

单机时，Orin 同时承担下表中的感知和规划职责。规划进程通过 ROS 读取独立的 OCC 进程，仍使用 `map_owner:=external`。不要再从另一台主机启动规划。启动前确认旧的场景、感知、CPS 连接和执行器已退出。先用 `--dry-run` 核对控制器地址、场景、地图配置和输出目录。默认控制器为 `192.168.0.10:10003`，可传 `--robot-ip` 和 `--robot-port`。

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=7
./deployment_ws/scripts/orin_plan.sh --dry-run
./deployment_ws/scripts/orin_plan.sh
```

如果已经用 `./deployment_ws/scripts/acceptance.sh orin` 启动了感知和建图，改用 `./deployment_ws/scripts/orin_plan.sh --plan-only`，两端须使用相同的场景和观测配置。普通的 `orin_perception.sh` 缺少 OCC，不能直接复用。Ctrl+C 退出时，独立启动的感知和建图进程仍由原终端管理。

待传感器、模型和规划服务就绪，在同一仓库的另一终端运行下方命令。退出码 0 的含义见「检查与预览」。该检查不会提交规划请求，也不读取完整快照。

```bash
unset ROS_LOCALHOST_ONLY
ROS_DOMAIN_ID=7 ./deployment_ws/scripts/acceptance.sh check
```

首次在 Orin 合并构建时，在「首次安装」列出的硬件依赖之外，准备 Humble MoveIt、华沿 SDK、SciPy 和 trimesh。在未加载其他工作区的终端执行以下命令。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src deployment_ws/src \
  --packages-up-to luggage_decision_core luggage_orin_bringup elfin_trajectory_executor pymoveit2 \
  --cmake-args -DBUILD_TESTING=OFF
```

## 两台主机的职责

| 运行位置 | 数据与服务 |
|---|---|
| Orin | D555 彩色与对齐深度、YOLO-World、吸取域观测、Mid-360、自遮挡过滤和 OCC。只订阅关节反馈 |
| 规划主机 | 唯一只读 CPS 连接、关节反馈、TF、MoveIt 场景和抓放联合规划预览 |
| 任一主机 | 按操作员选择订阅现有话题并录制，不创建第二个设备连接 |

预览使用部署场景和外部 OCC，启动时不初始化地图。场景独立于历史 Atlas 校验。通过底层启动文件显式指定部署清单时，仍须通过完整的清单校验。

## 一条命令启动双机

在规划主机替换下方 SSH 用户、主机名和 Orin 上的仓库绝对路径。先加 `--dry-run` 查看命令、配置摘要、控制器地址和输出目录。去掉它才会连接。

```bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=7
./deployment_ws/scripts/acceptance.sh plan \
  --orin-host user@orin --orin-root /home/user/elfin_humble_ws
```

此方式要求已核验 SSH 主机密钥，能免交互登录，且远端非交互环境能找到传感器依赖。SSH 只启动 Orin 的 `orin` 角色。两端使用相同版本和默认配置。规划主机发现 SSH 子进程退出时会停止本次启动。断网后重试前，在两端核对是否有残留节点。

也可分别启动。先在规划主机运行第一行，再在 Orin 运行第二行。已通过 SSH 启动时无需重复运行。

```bash
./deployment_ws/scripts/acceptance.sh plan
./deployment_ws/scripts/acceptance.sh orin
```

- 规划主机默认连接 `192.168.0.10:10003`，目标采样率 50 Hz。可用 `--robot-ip`、`--robot-port`、`--rate-hz` 覆盖。实际频率以 `/elfin/cps_rate` 为准。规划记录在 `~/robotarm_bags/plan_时间戳/launch.json`，也可用 `--run-dir` 指向新目录。
- 默认场景为 [现场标定](../src/luggage_description/config/scene_tf_site_20261210.yaml)，顶板 2.117 m。默认 [观测配置](../src/uld_occ_observer/config/observer.yaml) 使用 10 mm 栅格。自定义时分机启动，分别传 `--scene 文件 --observer 文件`，核对两端同类文件摘要。地图有效配置见规划目录中的 `map_owner`。
- 规划主机提供 TF、MoveIt 静态场景、原生验证服务和 `/joint_operation/prepare`。当前实机预览采用 `canonical`、外部 OCC、模拟真空和禁用轨迹执行的 MoveIt。该模式不读取历史 Atlas，仿真专用的自适应 C++ 搜索仍未开放给实机。

## 检查与预览

等相机时钟锁定、YOLO 加载、TF 就绪和雷达完成融合。在规划主机新开终端，与启动端使用相同的 `ROS_DOMAIN_ID`。

```bash
./deployment_ws/scripts/acceptance.sh check
```

退出码 0 表示观察到唯一的 `/joint_states` 来源 `cps_telemetry`、六轴反馈、规划服务和静态物体，收到图像、内参、YOLO 消息、原始及过滤后的点云，并核对了自遮挡模型、地图几何和配置、有效状态和本轮融合回执。非零退出时按输出排查。可先用 `check --s20-only` 单独检查 S20 与规划端。

- 关节源冲突或发现轨迹执行服务时，检查 ROS 域以及其他进程。脚本不会自动停止已有程序。
- 无图像时检查 D555 序列号、时钟锁定和链路 MTU。无 OCC 回执时检查 LiDAR、两机时钟、关节与 TF 时间范围、空载遮罩确认和两端配置。单独启动 Orin 需要等待规划主机提供这些输入。
- 此配置下 Humble 的 MoveIt 可能报告 `No 3D sensor plugin(s) defined for octomap updates` 和 `No controller_names specified`。这里使用外部 OCC，未配置 MoveIt 内置地图采集和运动控制器。仍须通过上述检查。
- 消息可达不能证明识别正确或存在可行轨迹。现场需要实际规划预览时，使用下方已有工具查看入参。传入本次 `--run-dir`、独立核准的场景和机器人标定摘要、目标体素区域、静止判据与操作员信息。按会话提示显式确认交接。保留会话输出目录和 `launch.json`。

```bash
source scripts/setup/env.sh
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
ros2 run luggage_planning manual_handoff.py --help
```

## 选择话题录制

另开终端运行下方第一行进入菜单。输入空格分隔的编号、话题 ID 或一个预设名，回车默认选 `acceptance`，输入 `q` 退出。后几行是独立用法。脚本只订阅已有话题，不会再启动设备。

```bash
./deployment_ws/scripts/acceptance.sh record
./deployment_ws/scripts/acceptance.sh record --list
./deployment_ws/scripts/acceptance.sh record --topics acceptance -n cell01
./deployment_ws/scripts/acceptance.sh record --topics s20 -n arm01
./deployment_ws/scripts/acceptance.sh record --topics joint_states,cps_telemetry,joint_motion --dry-run
```

`s20` 包含关节、TCP、故障、TF、采样率和真空 IO。`acceptance` 还包含原生 RGB-D 和内参、语义输出、吸取域、LiDAR、过滤状态和 OCC 回执。原始图像和点云带宽高，优先在 Orin 本地录制并预留磁盘空间。部分事件话题需要检测到目标才有数据。录包不会保存全部服务请求或完整 OCC 快照。

默认目录 `~/robotarm_bags`，可用 `-o` 指定父目录。每次使用新的 `-n` 名称。默认 SQLite3，装有 MCAP 插件时可选 `--storage mcap`。先在录制终端按 Ctrl+C，等缓存写完，再停止规划和感知。分机启动时两端分别停止。用 `source scripts/setup/env.sh` 后执行 `ros2 bag info ~/robotarm_bags/cell01` 检查消息数。

| 话题 | 验收读数 |
|---|---|
| `/joint_states` | 六轴位置 rad、速度 rad/s，本站的 `effort` 存放电流 A，不能用作扭矩 |
| `/elfin/cps_telemetry` | v6 JSON。实际位置、速度、加速度、jerk、电流，指令位置、速度、电流，TCP、IO、各项读取状态和实际采样率 |
| `/elfin/joint_motion` | 运动量、来源、控制器限值、超限标记和急停状态 |
| `/elfin/joint_kinematics`、`/elfin/tcp_pose` | 关节反馈与指令位置、末端位姿 |
| `/elfin/cps_rate`、`/elfin/robot_fault` | 设定频率、实测频率、读取耗时和故障记录 |

速度优先读取 CPS，回退时标为 `finite_diff`。加速度和 jerk 按实际采样时间差分得到。导数还未建立时来源为 `none`。指令速度 `q_cmd_vel_deg_s` 和指令电流 `i_cmd_a` 缺失时为空数组，检查 `sample_ok`、`q_cmd_vel_source` 与 `i_cmd_source`。实际电流见 `i_a`。区分 `/vacuum/io` 的现场读数与 `/vacuum/state` 的模拟状态。

## 首次安装

两端使用 ROS 2 Humble、系统 Python 3 和未激活 conda 的终端，校准时钟并确保 DDS 能跨机发现。避免叠加旧安装或 Jazzy 工作区。规划主机需要华沿 CPS Python SDK，可用 `HUAYAN_SDK` 指定含 `CPS.py` 的目录。

```bash
source scripts/setup/env.sh
scripts/production/build.sh --evidence "docs/status/evidence/s20-build-$(date +%Y%m%d-%H%M%S)"
```

Orin 需要 CUDA 版 PyTorch、YOLO-World 权重、D555 DDS 库 `/home/hku_reconova/librealsense_dds/lib`、RealSense 驱动和 Livox SDK。默认读取 `deployment_ws/livox_ws/env.sh`，可用 `LIVOX_WS` 指定包含 `env.sh` 的目录。核对 D555 默认序列号 `419222302385`、[相机配置](config/d555_orin.yaml) 和 [Mid-360 配置](config/MID360s_config.json)。D555 网卡默认 `eno1`，可设置 `ORIN_JUMBO_NIC`。验收入口要求 MTU 9000，不会自动重置网卡。Orin 构建命令如下。

```bash
source scripts/setup/env.sh
colcon build --base-paths src --paths deployment_ws/src/luggage_orin_bringup \
  --packages-up-to luggage_orin_bringup --cmake-args -DBUILD_TESTING=OFF
```

## 箱体顶面只读测量

在仓库根目录加载环境。每次使用新的输出目录。两机分别运行 watch，
确认两机加载同一构建的消息，且地图有效性只有一个发布者。
启用快速顶面时，两机都要先构建并加载含 BoxTopEstimate 的 luggage_msgs，
确认 topics.G 存在且有发布者。旧版消息仍可测完整检测。

```bash
source scripts/setup/env.sh
probe=src/luggage_perception/scripts/box_plane_bench.py
python3 "$probe" watch --warmup 15 --seconds 30 --out "$OUT/live"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 "$probe" replay --input "$INPUT" --out "$OUT/replay"
```

watch 记录预热、到达窗口和两秒收尾的 frames.jsonl。timings.csv 保留单调时钟和阶段耗时。
summary.json 按窗口到达时间统计 YOLO、G、D、V、O。J 取 Orin 的
`/luggage_detector/plane_trace` 中 joined 的单调时钟，并要求同戳 tf_ready。
只在 Orin 使用 J、G/J、D/J 和匹配延迟。规划机按 G_with_tail 核对接收。
无事件的旧版无法测 J。raw_pair 只统计 join_trace 中深度和掩膜时间相等的记录，
历史浮点秒精度不足以证明纳秒匹配。losses 为每个 YOLO 戳保留一个终态。
空窗口、时钟回跳和缺失测量均不可据此宣布通过。

另行开启现场环形录制。失败时保留前后各两秒的 RGB、深度、内参、掩膜、TF、
关联输入、平面、吸取输出、队列事件和地图回执。探针只保存元数据。
回放仅接受固定 SHA256 的可信 fresh.bin 和 cases.bin。每种输入预热一轮，
再记录一轮，按输入分别统计成功数、拒绝原因和最近秩 P95。

在 `orin_perception.launch.py` 或 `pick_observe.launch.py` 上设置以下参数。三个开关默认均为 false。

| 参数 | 含义 |
|---|---|
| `publish_plane_trace:=true` | 在检测端记录配对、TF 和排队结果。测 J 时在基线和候选两侧都启用。 |
| `publish_box_top:=true` | 在动态模式发布 `/luggage/perception/box_top`。仅使用 valid 的本帧几何，yaw_valid 为假时忽略偏航。 |
| `async_suction:=true` | 需要同时启用快速顶面、语义分割和动态顶面。连续模式下单个评估线程最多保留一帧待处理输入，优先保留新鲜实测帧。request 和 event 仍同步评估。 |

BoxTopEstimate 的 header 使用采集时间和世界坐标系，frame_seq 来自 YOLO。
不要用它替代包含吸取结果的 DetectionFrame 或给拾取授权。比较两机时保留
stamp、generation、instance_id、世界系和光学系。缺少身份字段的旧汇总需要重新生成。
关闭异步评估后再关闭快速顶面。两机都需重新构建消息，当前配置不会热切换。

用 `python3 src/luggage_perception/luggage_perception/eval/box_plane_gate.py campaign.json --out report.json`
汇总。campaign.json 的 S 和 E 分别是单箱和空场的 5 轮数组。每轮包含 base、parent、
orin、planning 四个相对目录，各含独立的 summary.json。parent_fast 为真表示父版本也有快速顶面。
报告只判定性能与观测到的身份错误，场景切换、版本和拾取授权另行验收。
