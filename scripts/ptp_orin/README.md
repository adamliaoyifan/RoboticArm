# Orin 单机 MID360 对时实验

要回答两个问题。换授时方案后，雷达点和关节状态能否更准确地对应同一物理时刻？规划抢占计算资源时，观测到达和使用是否变迟？

在同一台 Orin 上保留感知、OCC、场景、关节遥测和规划。先用同一套授时比较规划空闲与繁忙，再比较授时方案。每轮只改一个条件。只读实验不启用执行器，不改系统时间，不向控制器发送运动命令。

## 分支范围

本分支基于 `d1510caa7`，选择性变基 [现场提交 2ea4b47f4](https://github.com/zhangsir0/RoboticArm/commit/2ea4b47f4d4704305566c296c0ea7fe5e2985a41)。首个提交 `bd85240c7` 留下原时序窗口、两个测试及两份服务样本。后续适配 50/100 Hz、重复时间戳、换代、主机只读查询和回放。新增工具均需显式调用，现有 launch 不会加载。保留主线 CPS 打戳、控制、外参、规划、OCC、IMU 默认配置和每片 25 ms 的去畸变逻辑。

[部署样本](reference/)用作审阅材料。现场顺序为系统钟先稳定，`ptp4l` 提供主钟，`phc2sys` 从 `CLOCK_REALTIME` 校准网卡 PHC。样本绑定 `eno1`，令 PHC 携带 UTC，启动后等待 1 s。该约定、驱动等待时间和服务重启行为都要由现场复核。不能直接安装样本或假定 UTC 偏移是 0 或 37 s。参见 [phc2sys 同步方向](https://www.linuxptp.org/documentation/phc2sys/) 和 [LinuxPTP 3.1.1 的主钟时间标志](https://github.com/richardcochran/linuxptp/blob/v3.1.1/clock.c#L1054)。即使人为填写 `utc_offset`，主钟也可能不声明 `currentUtcOffsetValid`，这种情况下保留原始读数并拒绝时间尺度验收。

## 先确认可以测什么

| 证据 | 对照方法 | 能得出的结论 |
|---|---|---|
| 主机和网卡 | [host.py](host.py) 每秒经本地 [pmc](https://www.linuxptp.org/documentation/pmc/) 查询主钟、端口、域及时间尺度。用两次系统读数夹住一次 [PHC 读数](https://man7.org/linux/man-pages/man3/clock_gettime.3.html) | 本机 PHC 与系统钟的偏差区间。不能证明雷达锁定或系统钟对 UTC 的绝对精度 |
| 雷达自身 | 留存设备序列号、固件、原始锁定和偏移诊断，导出 `ptp.csv` | 在来源和符号核实后，检验雷达相对主机的偏移及连续性 |
| 点云、关节与 IMU | [report.py](report.py) 按每帧所有点的最早与最晚时间计算，保留交错回波和零坐标点。用关节时间戳从两侧包围全帧 | 采样时间覆盖、间隔和记录时延。回波交错不等于整帧时钟回退 |
| 调度 | [observe.py](observe.py) 保存订阅回调时的系统时间及单调时间，与 MCAP 按唯一帧头匹配 | 该旁路订阅器与录包器所见的时延。两者都不能代表网卡硬件收包或规划器取图时间 |
| 几何与规划 | 核对独立平面、边缘、OCC 回执和实际 Prepare 记录 | 对时改进能否减少运动重影，规划繁忙时地图是否依然新鲜 |

`/clock_sync/d555` 只描述相机映射。`/clock_sync/master`、`time_type=1`、主机端口为 MASTER 以及消息年龄都不能单独判定雷达锁定。CPS v6 的 `refresh_ms` 涵盖一次刷新，不能当作单次读关节的 RTT。没有控制器采样证据时保留未知。若关节发布者运行在另一台机器，另测该主机到 Orin 的时差。

## 配对设计

1. 固定 Git 版本、安装件、ROS 域与 DDS 配置、传感器固件及频率、外参与场景摘要、负载、功耗模式、预热和录包话题。记录温度、降频、CPU/GPU、磁盘写入及队列异常。先重复相同条件 A/A，量化自然波动。用短窗对比开关旁路订阅的负担，主实验两边都保留旁路和录包。
2. 两种负载共用同一个只读 `local` 图。L0 保持规划服务空闲。L1 通过[现有预览流程](../../deployment_ws/ACCEPTANCE.md)发起获准的 `/joint_operation/prepare`，固定工况、候选限额与预算，逐次绑定新观测、地图代次和关节状态。记录每次请求时刻、受理、耗时、原因和地图修订号。固定相同请求节奏，不叠发。缺少有效输入、未受理或仅完成服务发现时，不算有效负载。禁止重复使用旧凭据或绕过人工交接。
3. A 为现场当前已批准的授时，B 为单独评审过的 Orin 硬件主钟方案。若 A 已采用 B，先完成 A/A 和 L0/L1，保留基线，不人为断钟。切换授时只在停止采集和运动的维护窗口进行，确认唯一主钟、PHC 控制者、驱动及设备锁定后再建新会话。
4. 建议每条件至少 5 个配对窗口，按 A/B 与 B/A 交替，同一授时内交替 L0/L1。稳定后预热至少 30 s，每窗记录 120 s。按窗口报告配对差和离散度，保留异常窗与分母。先做静止，再用已批准、可复现的空载正反向慢速和较快运动。运动数据可离线重放。运动期间若无法进行有效规划预览，将运动对时和静态负载结果分开。
5. 用[独立量具和平板、台阶](../g10_planes/lidar/fixture/README.md)比较静态偏差、逐帧点到平面 RMSE 的 P95、边缘厚度、地图误占与误清。反向运动有助于区分固定外参误差和相位误差。另在录包副本上人工偏移关节戳 ±1、±2、±5 ms 验证敏感性，保留原件。对时的初步预算可按 `允许的空间误差 / (雷达线速度 + 测距 × 角速度)` 估算，使用实际最大速度和距离，另给外参、关节采样和测距噪声留余量。缺少可观测的运动或独立时间参考时，不签发绝对采样精度结论。

主评分在分片前，统计所有原始扫描。分片后的几何评分同时报告整帧留存率和两组共同保留帧的结果。`25 ms × 4` 可能排除跨度大于 100 ms 的运动扫描。试验 `30 ms × 4` 时只改分片并单独配对，保持原点 5 mm 限制。融合开关、关节中点打戳和外参分别单独做实验。

## 使用方法

从仓库根目录运行，退出 conda。适用于 ROS 2 Humble、系统 Python、`numpy`、`yaml` 和 `mcap`。现场还需 rosbag2 MCAP 插件、`pmc` 和已授权的 PHC 及本地管理套接字读取权限。`run.sh` 直接加载本分支的 Python 源码。完整感知和规划使用现场已核验的同版构建。不要混用旧 overlay。

```bash
export ROS_DISTRO=humble
source scripts/setup/env.sh
T=./scripts/ptp_orin/run.sh
"$T" check -q
A=./deployment_ws/scripts/acceptance.sh
"$A" local --dry-run
```

若已有 `orin` 感知和建图，预览 `"$A" local --plan-only --dry-run`。仅启动 `orin` 缺规划端提供的关节和 TF。现场按[单机启动说明](../../deployment_ws/scripts/README.md)选一条路径，确认 `plan_only=true`、`start_executor=false`、唯一关节源和唯一地图写入端。图已正常运行时无需重启。下列命令只附加观察。

```bash
export ROS_DOMAIN_ID=7   # 与已运行图一致，按现场修改
source deployment_ws/scripts/acceptance_dds.bash
D=$(mktemp -d "$HOME/orin-ptp.XXXXXXXX")
printf '%s\n' "$D"
git rev-parse HEAD >"$D/revision.txt"
ros2 topic info --verbose /joint_states >"$D/joints.before.txt"
ros2 topic info --verbose /livox/lidar >"$D/lidar.before.txt"
HZ=50
TOPICS=joint_states,livox_cloud,livox_imu,clock_d555,clock_sync,cps_telemetry,tf,tf_static,self_mask_status,receipts,validity
R=./deployment_ws/scripts/record.sh
"$R" continuous --dry-run --storage mcap --topics "$TOPICS" -o "$D" -n data
```

`HZ` 取实际发布配置。单机只读遥测默认 50 Hz，100 Hz 仅用于单独的对应数据源或离线对照。双发布者使试次无效。确认 `/livox/lidar` 是 26 字节 `PointCloud2`。不要在同名话题混入 `CustomMsg`。检查录包器按原图 QoS 订阅。

以下主机检查只适用于单端口、Orin 为主钟的候选。预先从独立配置确认网口 `IFACE`、PTP 域 `PTP_DOMAIN`、主钟 `GM` 和整数秒差 `PHC_MINUS_UTC_S`。PTP 域与 ROS 域分别配置。`GM` 使用 `pmc` 的小写十六进制 6.4.6 格式。默认本地套接字为 `/var/run/ptp4l`，可用 `--socket` 指定。外部主钟或多端口需另行评审。若无主机证据，跳过 `host`，只做描述性分析。

```bash
"$T" host --iface "$IFACE" --domain "$PTP_DOMAIN" --gm "$GM" \
  --phc-minus-utc-s "$PHC_MINUS_UTC_S" --seconds 150 --out "$D/host.jsonl" &
HOST_PID=$!
"$T" observe --joint-hz "$HZ" --seconds 150 --out "$D/callbacks.jsonl" \
  --arrivals "$D/arrivals.csv" &
OBS_PID=$!
```

设备诊断先于录包开始，后于录包结束。确认旁路输出有唯一来源、主机采样在持续更新再开始录制。预留约 10 s 前沿，录满约 120 s 后在前台用 Ctrl+C 正常停止 `record.sh`。不要提前停止两个观察进程。

```bash
"$R" continuous --storage mcap --topics "$TOPICS" -o "$D" -n data
ros2 topic info --verbose /joint_states >"$D/joints.after.txt"
ros2 topic info --verbose /livox/lidar >"$D/lidar.after.txt"
wait "$OBS_PID"
if [[ -n ${HOST_PID:-} ]]; then wait "$HOST_PID"; fi
```

设备诊断按[仓库 U1 约定](../g10_planes/lidar/fixture/integrity.py)保存到 `$D/ptp.csv`。表头为 `stamp_ns,locked,lidar_minus_host_ns,source`。每行依次是主机 Unix 纳秒、锁定 1 或 0、雷达减主机的有符号纳秒差、`livox_ptp:<设备序列号>`。保留原始诊断和导出依据。工具不启动第二个 SDK，也不会从点云倒推或补造此文件。

[Mid‑360 协议](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md)和 [SDK2 字段](https://github.com/Livox-SDK/Livox-SDK2/blob/master/include/livox_lidar_def.h)中的 `last_sync_time`、`time_offset` 和 `time_sync_type` 可用于核对固件能力。需先确认实际机型、时间尺度、数据新鲜度、锁定判据和同步源到主机的偏移。设备内部时间减同步源的读数未经这些验证不能直接填入 `lidar_minus_host_ns`。

```bash
"$T" report "$D/data" --joint-hz "$HZ" --arrivals "$D/arrivals.csv" \
  --trace "$D/scans.csv" --diagnostics "$D" >"$D/report.json"
```

分析已有录包可省略 `--arrivals` 与 `--diagnostics`。`--trace` 和采集文件拒绝覆盖，复跑时用不同路径。缺少证据时仍输出报告。`--diagnostics` 下两端时钟任一未知或不合格，退出码为 2。退出 0 只表示所要求的时钟检查通过，未开启严格检查时仅表示报告已生成。

## 判读和回退

- **主机**。核对域、接口、主钟和端口身份、硬件时间戳、PTP 时间尺度及有效 UTC 标志。去掉独立确认的整秒偏移后，PHC 相对系统钟的区间两端均须在 ±1 ms 内。连续采样间隔不超过 2 s，与单调钟比较的相邻系统钟跳变不超过 1 ms。1 Hz 抽样仍可能漏掉短暂失锁，保留授时服务日志并检查异常。工具只校验本机相对偏差。
- **雷达**。同一设备全程锁定，诊断从两侧覆盖扫描，间隔不超过 2 s。按 U1 检查绝对偏移 P95 ≤ 1 ms、最大 ≤ 2 ms。`UNKNOWN` 表示证据不足。主机通过和设备通过分别记录。
- **数据**。报告帧内倒序数、帧间超过 150 ms 的间隔数、IMU 间隔和关节覆盖率。每个用于运动几何评分的扫描需两侧关节包围，覆盖段内相邻关节间隔 ≤ 50 ms。不得把未覆盖帧静默删除。`callbacks.jsonl` 每秒记录近 3 s 的窗口、故障计数、发布者和代次。`arrivals.csv` 逐帧留存回调时间，重复戳不配对，跨代次或整帧回跳不拼接。分开看 `log_minus_last_point_ms` 与 `callback_minus_last_point_ms`。追踪规划使用的地图时间还需对应并核实 Prepare 的输入版本和 OCC 回执。
- **决策**。先过时钟和数据检查，再对比同负载的 A/B 几何及地图结果，同授时的 L0/L1 对比调度。对齐稳定但繁忙时尾延迟上升，优先查 CPU、DDS 和录包负担。建议将同负载下 Prepare P95 或观测延迟 P99 恶化超过 5% 设为复查线，在 A/A 噪声超过该值时增加重复。报告实际样本数，样本少时列出原值和最大值。出现新误清、有效扫描丢失增加或几何结果恶化，暂停推广并复核原始输入。
- **回退**。在离线副本验证失锁、主钟切换、时间跳变、设备重启和重锁。现场出现这些事件、发布者冲突或授时来源不明时停止本轮，保留记录，按已批准流程恢复之前的授时配置。稳定后另建目录和代次复测。切回原代码只需退出旁路并恢复原工作树，该操作不会改变已经运行的授时服务。
