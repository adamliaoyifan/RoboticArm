# S20 与 Orin 单机和双机验收

现场联调先做 [P0-1 双机只读验收](../plans/2026-12-15-loading-priorities.md)。新 C++ 规划器接入实机预览单独验收，见同一清单的 P0-5。

忘记启动顺序时，运行 `./deployment_ws/scripts/acceptance.sh` 查看[启动配对速查](scripts/README.md)。
在各主机的仓库根目录运行 [acceptance.sh](scripts/acceptance.sh)。规划主机连接 S20，只读采样并启动联合规划服务。Orin 采集 RGB-D、运行 YOLO-World 和 Mid-360 LiDAR 建图。**只有规划主机发布关节状态。** 录制可以在任一台主机单独启停。

启动前确认工具空载，现场标定与配置相符。不要同时运行现场执行器、其他 CPS 客户端、关节模拟器或回放。启动脚本不会上电、使能、下发运动、操作真空、声明空舱或发送规划请求。

正常退出按一次 Ctrl+C。另开终端运行 `./deployment_ws/scripts/acceptance.sh status` 查看登记任务，`stop` 停止本机当前仓库和域内的登记任务，`cleanup` 只清理管理进程已退出的残留。分机需分别核对。参见[退出和残留清理](scripts/README.md#退出和残留清理)。

## 双机 DDS 配置

两端在各自的 ROS 终端运行 `./deployment_ws/scripts/acceptance.sh dds`。应看到相同的 `ROS_DOMAIN_ID=7`、`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 和 `discovery=SUBNET`。如需覆盖域，在两端显式设置同一个 `ROS_DOMAIN_ID`。脚本保留已设置的值，包括 0。

验收入口使用 Fast DDS 默认传输和子网发现，忽略旧 XML、静态对端、Discovery Server 和仅本机发现设置。独立运行 ROS CLI 时，在加载 ROS 和工作区后执行 `source deployment_ws/scripts/acceptance_dds.bash`。已有进程不会自动切换。可用 `ros2 topic list --no-daemon --spin-time 3` 绕过旧 CLI 缓存。

现场规划机使用 Jazzy，Orin 使用 Humble。跨版本端点可能显示 `_NODE_NAME_UNKNOWN_` 并产生 `sequence size exceeds remaining buffer`。用实际消息验证收发，例如 `timeout 8 ros2 topic echo /joint_states --once --qos-reliability best_effort`。节点归属无法核实时保留原有验收检查。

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

## G10 只读选面

在 Orin 上将 `B` 设为已核验的原生预扫描目录。历史体素导出只能用于显示。先核对场景、相机和吸取摘要。

```bash
./deployment_ws/scripts/acceptance.sh g10 "$B" --plane-study --dry-run
```

1. 确认原有规划、感知和执行器已退出。运行 `./deployment_ws/scripts/acceptance.sh g10 "$B" --plane-study`。
2. 等待地图恢复并收到新的融合回执。另开终端运行 `./deployment_ws/scripts/acceptance.sh check`。
3. 同一 ROS 域另开终端，运行 `./deployment_ws/scripts/web_lite.sh --prescan "$B" --plane-study`。在本机访问 <http://127.0.0.1:8789>。
4. 按[人工复核步骤](scripts/packing_review/README.md)运行 `./deployment_ws/scripts/packing.sh g10 1 --plane-study`。预览不授权运动或真空操作。

选面需要外部 LiDAR 地图、模拟真空接口和禁用执行的 MoveIt。执行器在线、缺少当前地图回执或摘要过期时，先核对 `launch.json`、当前地图和 ROS 域。退出时在各终端按 Ctrl+C，再用 `acceptance.sh status` 核对本机登记任务。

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

Orin 的 `check` 和 `check --s20-only` 在初始 2 秒采样后确认唯一 CPS 关节源，随后最多再等 15 秒，确认 `/joint_operation/prepare` 能匹配 `PrepareJointOperationV2` 客户端。等待期间继续接收遥测，不发送规划请求。若超时，查看启动终端中 `joint_operation_prepare_node.py` 的日志。单独启动 `orin` 或 `sensors` 不会提供此服务。服务匹配成功后仍需检查 MoveIt 场景和相应数据流。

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

## 轻量网页预览

在已经运行感知的 Orin 上另开终端，从仓库根目录运行。脚本使用 Humble、系统 Python 3、aiohttp、NumPy、OpenCV 和已安装的本仓库 ROS 包。它只连接已有数据源，不会启动驱动或发送运动请求。

```bash
ROS_DOMAIN_ID=7 ./deployment_ws/scripts/perception_web.sh
```

本机打开 <http://127.0.0.1:8787>。远程查看可在电脑上执行 `ssh -N -L 8787:127.0.0.1:8787 用户名@Orin地址`，然后访问同一网址。默认仅监听本机，服务无身份验证。用 Ctrl+C 退出。

- 三维布局使用现场启动入口的 S20 URDF、基座标定、末端组件和仓库中的 Gazebo ULD 视觉网格。无需启动 Gazebo。选择「俯视」「隐藏舱体」查看舱口和 OCC。端口被旧查看器占用时，可以加 `--port 8788` 启动新版。
- ULD 原点、姿态和舱口参考点以 `elfin_base_link` 为基准，接触点以 `container_link` 为基准。位置单位 m，角度单位 °。三维显示按名称映射唯一发布源的六轴 `/joint_states`，每 200 ms 查询一次。数据缺失、重复、过期超过 1 s 或时间戳超前超过 100 ms 时，回到 SRDF home 并标注静态参考。该姿态只用于显示，不会发布关节或 TF。
- 彩色图右下角可关闭场景小窗。小窗显示当前三维视角，并非按相机像素配准。选择「RGB + 舱口投影」时使用彩色相机内参和图像时间戳对应的 TF 绘制几何轮廓，不进行遮挡推断。缺少 TF 时等待，不用静态姿态推算现场投影。
- 彩色图可切换原图与 YOLO 叠加图。深度伪彩范围 0 到 4 m。彩色点云以时间差不超过 5 ms 的对齐深度和 RGB 结合彩色内参反投影，每 5 个像素抽样。顶部频率是本机订阅接收频率。浏览器按较低频率刷新。
- Mid-360 默认显示原始扫描。切换到 ULD 内部后按扫描时间查询 TF，优先使用自遮挡过滤点云，否则明确标记原始裁剪。按舱内尺寸和倒角裁剪。缺少 TF 时不显示裁剪结果。拖动旋转，滚轮缩放，双击复位。
- 建图就绪后点击「读取 OCC 快照」。按需分页读取同一快照的占据体素中心和相对舱底的保守高程，点云最多显示 16000 点。黑色表示没有占据高度，不能由此推断为空闲。默认手动读取，也可勾选「OCC 每 6 秒刷新」。暂停或隐藏页面时停止自动读取。显示的滞后是获取快照时距最后融合帧的时间，超过 2 秒标记「过期 · 仅预览」。规划端独立检查新鲜度。自定义场景时传入与建图一致的 `--scene 文件 --observer 文件`。默认使用现场配置和 10 mm 栅格。
- 暂停或隐藏页面会停止预览轮询，ROS 订阅仍在。正式测量性能前退出查看器，避免额外订阅和快照开销。

离线测试在加载 Humble 和仓库安装环境后运行 `python3 -m unittest discover -s deployment_ws/scripts/perception_web -p 'test_*.py'`。

## 选择话题录制

另开终端运行下方第一行进入菜单。输入空格分隔的编号、话题 ID 或一个预设名，回车默认选 `acceptance`，输入 `q` 退出。后几行是独立用法。脚本只订阅已有话题，不会再启动设备。

```bash
./deployment_ws/scripts/acceptance.sh record
./deployment_ws/scripts/acceptance.sh record --list
./deployment_ws/scripts/acceptance.sh record --topics all
./deployment_ws/scripts/acceptance.sh record --topics acceptance -n cell01
./deployment_ws/scripts/acceptance.sh record --topics s20 -n arm01
./deployment_ws/scripts/acceptance.sh record --topics joint_states,cps_telemetry,joint_motion --dry-run
```

`s20` 包含关节、TCP、故障、TF、采样率和真空 IO。`acceptance` 还包含原生 RGB-D 和内参、语义输出、吸取域、LiDAR、过滤状态和 OCC 回执。原始图像和点云带宽高，优先在 Orin 本地录制并预留磁盘空间。部分事件话题需要检测到目标才有数据。录包不会保存全部服务请求或完整 OCC 快照。

默认目录 `~/robotarm_bags`，可用 `-o` 指定父目录。每次使用新的 `-n` 名称。全量 `--topics all` 默认 MCAP，含隐藏话题，可加 `--skip-invalid-d555` 跳过[五路不兼容编码](README.md#常用命令)。其他验收选择默认 SQLite3，装有 MCAP 插件时可选 `--storage mcap`。先在录制终端按 Ctrl+C，等缓存写完，再停止规划和感知。分机启动时两端分别停止。用 `source scripts/setup/env.sh` 后执行 `ros2 bag info ~/robotarm_bags/cell01` 检查消息数。

| 话题 | 验收读数 |
|---|---|
| `/joint_states` | 六轴位置 rad、速度 rad/s，本站的 `effort` 存放电流 A，不能用作扭矩 |
| `/elfin/cps_telemetry` | v6 JSON。实际位置、速度、加速度、jerk、电流，指令位置、速度、电流，TCP、IO、各项读取状态和实际采样率 |
| `/elfin/joint_motion` | 运动量、来源、控制器限值、超限标记和急停状态 |
| `/elfin/joint_kinematics`、`/elfin/tcp_pose` | 关节反馈与指令位置、末端位姿 |
| `/elfin/cps_rate`、`/elfin/robot_fault` | 设定频率、实测频率、读取耗时和故障记录 |

速度优先读取 CPS，回退时标为 `finite_diff`。加速度和 jerk 按实际采样时间差分得到。导数还未建立时来源为 `none`。指令速度 `q_cmd_vel_deg_s` 和指令电流 `i_cmd_a` 缺失时为空数组，检查 `sample_ok`、`q_cmd_vel_source` 与 `i_cmd_source`。实际电流见 `i_a`。区分 `/vacuum/io` 的现场读数与 `/vacuum/state` 的模拟状态。

## 首次安装

以下首次安装步骤使用 ROS 2 Humble、系统 Python 3 和未激活 conda 的终端，校准时钟并确保 DDS 能跨机发现。避免叠加旧安装或 Jazzy 工作区。规划主机需要华沿 CPS Python SDK，可用 `HUAYAN_SDK` 指定含 `CPS.py` 的目录。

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

## Orin 单机诊断与退出复核

D555 启动脚本用 `ping -M do -s 8972` 检查禁止分片的 9000 字节 IPv4 报文。该检查独立于 DDS 发现和 RGB-D 接收。主机 MTU 9000 不代表相机或交换机支持同样大小。可在停流后以 `~/librealsense_dds/bin/rs-dds-config --serial-number 419222302385` 读取相机配置。检查实际出图时分别记录彩色和对齐深度接收率以及 DDS 丢样日志。避免仅根据 ping 结果修改相机参数。

在已有 Humble Livox 工作空间中，停驱动后可运行 `deployment_ws/scripts/build_livox_humble_sdk.sh` 重建启动时使用的共享 SDK。已验证 SDK 源码版本为 `08f523c9`。脚本保留上游源码，将临时构建目录与旧库备份路径打印到终端。回退时在停驱动后将该目录的 `original.so` 复制回 `sdk_prefix/lib/liblivox_lidar_sdk_shared.so`。脚本只更新这个共享库，未改静态库或其他安装副本。检查启动日志中的 `[mid360]` SDK 目录。主机调试点云 UDP 端口默认为 26632，可在构建时设置 `LIVOX_DEBUG_PORT`，须选择未占用端口。数据及 IMU 仍使用 56301 和 56401。SDK 内部 C++ 符号保持局部，避免其自带 spdlog 与 ROS 系统日志库共享析构实现。

持续感知开启后，在已加载安装环境的另一终端检查实际端点和至少十个不同时间戳的标签掩码。标签掩码发布和订阅使用 BEST_EFFORT，支撑深度和实例掩码保留 RELIABLE。退出测试使用独立解释器，不连接硬件。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ROS_DOMAIN_ID=7 ORIN_LIVE_QOS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -qs src/luggage_perception/test/test_orin_mask_qos.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/luggage_perception/test/test_standalone_runtime.py
```

按 Ctrl+C 停止单机感知后，核对七个进程均正常退出，无 SDK 绑定失败、内存释放错误、QoS 冲突、重复关闭或无效上下文发布。确认设备端口已释放再重启。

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
