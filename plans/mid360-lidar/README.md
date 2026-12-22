# Mid-360S 离线实验交接与复跑

按[测量与飞点过滤实验计划](TASK.md)执行。主文档附 [LiDAR 前端图](figures/lidar-frontend.svg)、[FK 去畸变图](figures/deskew.svg)和 [OCC 融合图](figures/occ.svg)。先复现三档测量，再对照 Veil 和逐片 ROR，最后只读核验固定配置的 OCC。此页提供分支、命令和参数。既有配准抽测另存于[讨论资料](REGISTRATION.md)，不要求安装其依赖。

[图文版](TASK.html)可在检出后用浏览器打开，三张图均已内嵌。文档与离线评测工具随 `origin/test/g7-on-ab-20261219` 提供。原始 MCAP 另供。

## 默认观测和缺失数据

下表是指定版本的启动配置。发布者是否活跃、是否有有效帧、地图是否真正融合，需分别举证。现场入口仅供核对配置。离线使用启动预览、构建与文件回放命令。

| 入口 | 默认启动或消费 | 默认没有或需要额外条件 |
|---|---|---|
| `acceptance.sh sensors` 或直接运行 `orin_perception.sh` | D555 彩色与对齐深度、两路 CameraInfo、时钟映射、连续 YOLO、overlay、Mid-360 驱动。相机配置 640×360 @ 15 Hz，雷达 `xfer_format=0` | 无 OCC、无地图雷达前端。相机驱动点云、红外、吸取域发布、独立箱顶发布、平面跟踪默认关 |
| `orin_perception.sh --with-map` | 上述感知加直接 C++ 雷达前端、遮挡过滤、LiDAR 单源 OCC | 感知端不产生机械臂关节与场景 TF。单独启动无法保证融合。直接调用时吸取域发布仍默认关 |
| `acceptance.sh orin` 或 `local` 新启动的感知端 | 包含 `--with-map`，明确开启 `publish_suction_top_domain`，连续拾取。验收场景为 `scene_tf_site_20261210.yaml` | 规划端提供唯一关节源和机器人、场景 TF。双机 `orin` 不含该端。预扫描恢复要显式指定，`local --plan-only` 只复用已有感知 |
| Python 抓取快照 `SyncedObservation` | 相机配对、内参、关节运动门控。Orin 配对容差 50 ms，几何使用上限 5 ms | `enable_lidar_output=false`、`enable_imu=false`。雷达字段为 None，`lidar_ok=false`。强开会报错。地图独立接收雷达 |
| 硬件建图前端 | `/livox/lidar` 的绝对 ns 点时间、六轴位置插值、运动分片、tag 和 0.1 m 近距过滤、自遮挡与载荷屏障。组合参数 `direct_lidar_admission=true`、`require_settled=false`、`deskew_enabled=true` | 静止旁路标记 `deskewed=false`。原始 IMU 可有数据，Tier 1、veil、ROR 默认关。结构校准文件默认空。D555 深度未融合进该地图 |
| 硬件 OCC | 10 mm 网格，接收和融合等待队列各 1 帧。命中/未命中概率 0.7/0.4，阈值 0.5，clamp 0.1192 至 0.971，雷达 free-ray pullback 0 m | 未命中射线以外的遮挡区不能直接算空闲。无默认完整舱内扫描保证，未观测体素仍为 unknown |
| Gazebo 的 `observed_cpp_vertical.yaml` | 20 mm、LiDAR、bounded_surface、按事件拾取。稠密光栅经 5 帧轮换采样 | 没有真实逐点采集时刻和 Livox IMU，`operation_launch.py` 关闭 deskew。不要把此配置当成实机默认 |

核对顺序为 [验收参数](../../deployment_ws/scripts/acceptance.py) → [Orin 感知](../../src/luggage_perception/launch/orin_perception.launch.py) 与 [预处理配置](../../src/luggage_perception/config/preprocessor_d555_orin.yaml) → [建图启动](../../deployment_ws/src/luggage_orin_bringup/launch/orin_mapping.launch.py) → [组合参数](../../src/luggage_mapping/luggage_mapping/composition.py) → [网格](../../src/luggage_description/config/cargo_grid.yaml) 与 [观察器](../../src/uld_occ_observer/config/observer.yaml)。启动参数可以覆盖节点声明的默认值。

### 哪一步没观测到

| 要回答的问题 | 读取什么 | 判定方法 |
|---|---|---|
| 雷达有没有采到 | `/livox/lidar`、`/livox/imu`、`/joint_states`、`/tf`、`/tf_static` | 检查类型、frame_id、帧间断、逐点跨度、六轴关节是否包围采样窗。IMU 不替代关节 |
| 点云有没有通过前端 | `/luggage/observation/lidar_status`、同前缀 `self_mask_status` 与 `lidar_points` | 统计 FILTERED、REFUSED 和原因。原始一帧可产生多片，按片中心时间对齐，保留每帧片数。滤后 timestamp 已可能重写，逐点评估必须取原始点 |
| 地图有没有更新 | `/uld_occ_observer/receipts` 与 `/uld_occ_observer/validity` | 用 sensor_id、input_stamp_ns、observation_id、地图身份串联。看 INTEGRATED、QUEUE_FULL、accepted_points、hit_keys、free_keys、queue_ms。不能用收到点云代替融合回执 |
| 舱内哪里还看不见 | 同一地图版本的完整体素快照、有效舱体掩码、来源标签 | 用 [entry_coverage.py](../../src/luggage_mapping/luggage_mapping/entry_coverage.py) 分开 sensor、structure、verified_free、legacy_declared、unknown。按入口/深部、地板/箱顶/边角画覆盖图。没有快照就报告缺证，不猜盲区面积 |
| 时钟是否同步 | 独立的 LiDAR 锁定状态、雷达减主机偏移、关节主机时钟关系 | `/clock_sync/master` 和 `/clock_sync/d555` 只证明相机相关诊断。接收时间差不作 PTP 真值 |

**已核验的四包**见 [topics.csv](topics.csv)。jerk5/6/7/8 分别有 2,004、583、2,346、1,251 帧原生雷达，均有 IMU、关节、TF、机器人描述、对齐深度及其内参、YOLO 和掩码。只有 jerk7/8 有压缩彩色，四包都缺彩色 CameraInfo。四包都没有滤后雷达、两种前端状态、地图回执、validity、吸取域和独立 PTP 真值。只能复现离线前端，历史现场的拒绝率、实际融合率、盲区位置均未证实。CSV 的 `absent` 表示没有该通道，0 表示通道存在但未记录消息。

**补采要求。** [录制预设](../../deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/record_topics.py) 中 `raw` 选 Zstd 深度和雷达，`native` 选原生，`native_occ` 才额外带地图输出。要核对吸取域可看 `acceptance` 预设。选择录制话题不会启动发布端。操作员需另核对机器人描述、地图快照和设备侧时钟记录。U1 的 `--d555` 加深度和内参，仍缺彩色，不能直接当作完整 RGB-D 外参包。

## 检出分支并运行基线测试

使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python。退出 conda。已有该分支最新检出的读者直接从加载环境开始。要新建独立检出，在已有仓库根目录运行下列命令。

```bash
git fetch origin refs/heads/test/g7-on-ab-20261219
git worktree add -b eval/lidar-offline ../mid360-eval FETCH_HEAD
cd ../mid360-eval
```

`b4a42dbe75a7e29680fb491e777adfec6e32866b` 是历史测量基线。复跑时保留含评测器的当前提交并记录 SHA。依赖见 `scripts/setup/install_dependencies.sh --dry-run`，另需系统 Python 的 mcap、NumPy、pytest 和 CMake 的 pybind11 开发头。

```bash
source scripts/setup/env.sh
git rev-parse HEAD
./deployment_ws/scripts/acceptance.sh sensors --dry-run
./deployment_ws/scripts/acceptance.sh orin --dry-run
bash scripts/g10_planes/lidar/fixture/record.sh
```

```bash
P=plans/mid360-lidar
bash "$P/check.sh" base
colcon build --base-paths src --packages-up-to luggage_perception uld_occ_observer --parallel-workers 3 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
ctest --test-dir build/luggage_perception -R '^test_lidar_frontend$' --output-on-failure
bash "$P/check.sh" native
bash "$P/check.sh" deskew
```

基础测试在未提供可选输入时有 95 项通过、10 项跳过。其中 9 项需要测试指定路径 `/tmp/observer-fsi-g1-core/observer_cli` 下的工具，提供本次构建的 CLI 后，104 项通过。剩余 1 项需要历史相机标定包。另有 native 两项 CTest、37 项融合测试和 deskew 3 项测试通过。另可单独运行 `ctest --test-dir build/uld_occ_observer -R '^observer_freespace_behavior$' --output-on-failure`。阅读 [感知架构](../../docs/architecture/perception_architecture.md)、[数据流](../../docs/architecture/sensor_data_pipeline.md)、[前端](../../src/luggage_perception/src/LIDAR_FRONTEND.md)、[运动补偿](../../docs/architecture/motion_compensation.md)。

### 导出离线 ZIP

在仓库根目录运行以下命令。ZIP 保留仓库相对路径，包含图文版、Markdown、SVG、基线摘要、复跑脚本和测试。查看图文版直接打开 `plans/mid360-lidar/TASK.html`。源码引用和编译需要完整的工作区。使用最新分支时无需另外解压 ZIP。

```bash
git archive --format=zip --output=../mid360-lidar-test-g7.zip HEAD -- \
  plans/mid360-lidar src/luggage_perception/scripts/lidar_deskew_eval
```

## P0.1 · K1 复现运动扫描和时间敏感性

负责人另行提供只读的四个 MCAP，约 20.8 GB，原包未随 Git 或附件分发。先核对 `bags.sha256`。若数据未到，先做 100.4 ms、时间乱序、关节空洞的单元测试，实机结论标为待复现。

```bash
P=plans/mid360-lidar
B="$HOME/work/robotarm_bags/teleop_jerk"
OUT="$PWD/docs/status/evidence/mid360-lidar/$(date +%Y%m%dT%H%M%S)"
mkdir -p "$OUT"
list="$PWD/$P/bags.sha256"
(cd "$B" && sha256sum -c "$list")
bags=("$B"/teleop_jerk{5,6,7,8}/*.mcap)
/usr/bin/python3 "$P/inspect_bags.py" "${bags[@]}" > "$OUT/topics.csv"
diff -u "$P/topics.csv" "$OUT/topics.csv"
/usr/bin/python3 "$P/timing_audit.py" "${bags[@]}" > "$OUT/timing.json"
E=src/luggage_perception/scripts/lidar_deskew_eval/evaluate.py
export OPENBLAS_NUM_THREADS=1
/usr/bin/python3 "$E" --jobs 4 --out "$OUT/side" "${bags[@]}"
/usr/bin/python3 "$E" --wall rear --out "$OUT/rear" "$B"/teleop_jerk5/*.mcap
```

核对[分档与指标口径](baseline/README.md)、[四包侧壁结果](baseline/summary.json)和[时序基线](baseline/timing.json)。默认通过、诊断恢复、可评分、所有偏移均可配对是不同集合。必须分别计数。

## P0 和 P1 还需要开发的离线工具

当前 [evaluate.py](../../src/luggage_perception/scripts/lidar_deskew_eval/evaluate.py) 和 [bindings.cpp](../../src/luggage_perception/scripts/lidar_deskew_eval/bindings.cpp) 能复跑 FK、空载自遮挡、平面残差和雷达相对时间偏移。现有输出没有 Veil、ROR、IMU 联合评分或端到端 OCC 结果。下表是后续工作，不要求改线上节点。

| 交付单元 | 依赖与文件 | 验证 |
|---|---|---|
| K1 原始量测 | 在离线评测目录扩展 `evaluate.py` 和单测，增加原始回波分组、标靶真值和跨主机时钟导入 | 核对原包摘要，测试单位、正负时间偏移、缺窗和失锁。用 A、B 单独核验绝对误差 |
| K2 过滤对照 | K1 固定帧清单后，扩展同目录 `CMakeLists.txt` 和 `bindings.cpp`，链接 [lidar_noise_filter.cpp](../../src/luggage_perception/src/lidar_noise_filter.cpp)。保留 `source_index`、各片时间、原点和删点原因 | F0 与基线点身份一致。合成单测和实机 C 分开报告。固定同一输入跑 F0 至 F3 |
| K3 只读打分 | K2 产出切片和点清单后，复用 [OCC 离线测试目录](../../src/uld_occ_observer/test/benchmark)的回放和评分能力，另写结果汇总 | 同场景空图、相同回放次序。用 D 串联原始帧、各片、地图回执和快照。先验输入不齐时列出缺项 |

建议结果目录含运行命令、配置、`timing.json`、`sensor_bins.csv`、`slices.csv.gz`、`filter_score.csv`、`occ_score.csv` 与 `decision.md`。IMU 零偏依赖历史。重放保留判定前至少 2.5 s 的样本及已锁存偏置的来源窗，或从初始化开始。不得向机械臂发命令。

## 现场采集与离线核验

[U1 采集说明](../../scripts/g10_planes/lidar/fixture/README.md)和[录制脚本](../../scripts/g10_planes/lidar/fixture/record.sh)提供六窗标记和完整性检查。使用默认雷达模式，不加 `--d555`。不带参数时 `record.sh` 只打印预览。现场动作与正式录包由获批操作员执行。

| 必备数据 | 来源 |
|---|---|
| 原始输入 | 默认 U1 录制 `/livox/lidar`、`/livox/imu`、`/joint_states`、`/tf`、`/tf_static`、`/robot_description` |
| 处理结果 | 默认 U1 订阅 `/luggage/observation/lidar_points`、`/luggage/observation/lidar_status`、`/luggage/observation/self_mask_status`、`/uld_occ_observer/receipts`。必须检查实际消息数 |
| 额外保存 | `/uld_occ_observer/validity`、同版完整快照、载荷与现场配置、时钟原始日志、独立量具记录和资源监测。默认脚本未包含这些证据 |

取得正式数据后，在仓库根目录加载环境。把 `U1_SESSION` 指向本次采集目录。检查输出目录需未使用。

```bash
F=scripts/g10_planes/lidar/fixture
S="${U1_SESSION:?set U1_SESSION to the recorded capture directory}"
/usr/bin/python3 -B "$F/integrity.py" "$S" "$S/bag" "$S/check"
sha256sum -c "$S/check/SHA256SUMS"
```

### 已有启动入口

以下为操作员获批后使用的配置示例。离线评测跳过本节。需加载该检出的 ROS、Orin bringup 和 Livox overlay。关节、机器人 TF、场景 TF 与载荷状态由现有唯一来源提供。不要并行启动第二个驱动或地图。这里显式选择验收现场配置，现场负责人须先核对实际场景和设备配置。

```bash
# A. 原始雷达与 IMU 采集，独立于建图
ros2 launch luggage_description mid360.launch.py \
  user_config_path:="$PWD/deployment_ws/config/MID360s_config.json" \
  frame_id:=livox_frame xfer_format:=0

# B. 单雷达建图，独立运行时启动驱动。若复用 A 的驱动，改为 start_livox:=false
export ROBOTICARM_ROOT="$PWD"
ros2 launch luggage_orin_bringup orin_mapping.launch.py \
  start_d555:=false start_perception:=false start_livox:=true \
  scene_tf_config:="$PWD/src/luggage_description/config/scene_tf_site_20261210.yaml" \
  observer_config_file:="$PWD/src/uld_occ_observer/config/observer.yaml" \
  cargo_map_resolution_m:=0.01
```

A 没有滤后点云与地图，只做原始性能测量。B 的三个 start 参数由被包含的 [orin_perception.launch.py](../../src/luggage_perception/launch/orin_perception.launch.py#L202) 读取。现有 `orin_perception.sh` 包装脚本仍会检查 D555、网卡和 CUDA，所以不要用它证明环境已完全脱离相机。上述直启配置已按源代码核对，尚无现场运行证明。先核实只有一套驱动、相机与 YOLO 未启动，且传感器和关节时间有效。

### 参数表

下表中“节点已有”表示 ROS 节点已声明，当前 Orin 顶层 launch **尚未逐项透传**。不能把这些键直接附到现有启动命令就认定生效。F0 至 F3 计划通过新增的离线参数传入配置，生产 launch 不改。

| 参数及当前值 | 来源与本次动作 |
|---|---|
| `start_d555=false`、`start_perception=false`、`start_livox=true` | 本任务启动覆盖，三者原默认均为 true。复用已有驱动时第三项设 false |
| `direct_lidar_admission=true`、`point_timestamp_unit=ns`、`require_settled=false`、`max_joint_velocity_rad_s=1.5` | 建图组合已有，主实验固定。速度门限不作为机械臂运动指令 |
| `deskew_enabled=true`、`static_joint_delta_rad=0.002`、`max_slice_duration_ms=25`、`max_slice_origin_travel_m=0.005` | 节点已有。30 ms 只用于离线分片诊断 |
| `imu_topic=/livox/imu`、`imu_tier1_enabled=false`、`imu_tier1_static_window_s=1.5`、`imu_tier1_gate_deg_s=5`、`imu_tier1_gravity_unhealthy_deg=1` | 节点已有。本轮不启用剔除 |
| `lidar_veil_filter_enabled=false`、`lidar_veil_angle_bin_rad=0.015`、`lidar_veil_max_ray_angle_deg=8`、`lidar_veil_min_depth_jump_m=0.04` | 节点已有。原始射线域过滤，保留原始时间边界 |
| `lidar_ror_enabled=false`、`lidar_ror_voxel_size_m=0.02`、`lidar_ror_min_neighbors=3` | 节点已有。去畸变和自遮挡后逐片过滤 |
| `filter_livox_tag=true`、`livox_tag_reject_mask=15`、`min_range_m=0.1`、`self_mask_padding_m=0.02`、`payload_mask_padding_m=0.040`、`require_payload_mask_barrier=true` | 固定准入与遮挡。原始测距在这些处理之前另取样，不放松线上保护 |

已启动的测试环境可用下列命令只读核验。
```bash
ros2 param dump /observer_self_mask
ros2 param dump /uld_occ_observer/uld_occ_observer
ros2 node info /uld_occ_observer/uld_occ_observer
```

## 验收与证据

每份结果含分支 SHA、输入 SHA-256、坐标系、时间单位、命令、有效/拒绝/缺证计数、结论和一个可复跑反例。重数据留在本机 `docs/status/evidence/mid360-lidar/<run>/`。按 [证据规则](../../.cursor/rules/debug-evidence.mdc) 引用原包、索引和时间窗。交付时附一个成功例和一个拒绝例的复跑命令。结论允许“保留默认”或“证据不足”，不得用合成通过替代现场验收。

### 复现证据最小清单

| 边界 | 每帧记录 | 失败触发与复查 | 窗口、格式与预算 |
|---|---|---|---|
| MCAP → 前端 | 文件哈希、原始序号、header、点时间范围、关节样本数、片数、拒绝原因 | 关节缺口、分片超限或时间倒退。按 K1 命令单包重放 | 原始帧及前后各 110 ms 关节数据，以原包索引保存。JSONL.gz 每包 ≤16 MiB |
| 过滤前后 | 各片点数和删除计数、索引摘要、分组时间 | 真边误删、台阶漏检或意外零输出。用原始索引重跑同一配置 | 异常帧保留逐点索引及关联切片，必要时含偏置初始化窗。索引 JSONL.gz 每组 ≤16 MiB |
| 前端 → 地图 | 原始帧与各片的对应关系、回执状态、地图版本、点和射线计数、耗时 | 缺片、拒绝或融合结果与控制组不同。按保存的命令重建同一初始地图并回放到首个分歧 | 从最近一致的检查点至分歧后首次回执，保存输入索引和配置，真值单独存放。每组索引 ≤16 MiB |
| 标定 → 评分 | 真值、时钟、输入摘要、窗口、拒绝和缺样计数 | 时钟失锁、真值缺失或超阈值。用 integrity.py 和对应评分脚本复核 | 完整测量窗与首尾关节括点。CSV 和图每组 ≤32 MiB |

以上为本计划的索引预算，原始 MCAP、检查点和独立真值保留在授权数据目录，按哈希引用。每次运行建议新增汇总与索引合计 ≤128 MiB，超限先停并标明未完成。每次保存运行起止、软件版本、CPU、内存与缺失清单。只读回放不额外录制全量传感器。计时区外写入追踪，比较开关追踪后的时间波动。保留审核使用的摘要和反例，临时构建物与证据分开存放。关键输入无法重放时，报告明确标为不可复现。
