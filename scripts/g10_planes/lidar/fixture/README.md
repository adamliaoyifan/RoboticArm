# U1 被动 LiDAR 夹具门禁（ROS 2 Humble）

`integrity.py` 冻结输入并检查 A18，`qualification.py` 离线复核后按 A19 输出合格的距离和入射角组合。两个脚本都只读现场输入，不连接 ROS 图。合成测试不能签发 H4 实机资格。现场采集须先通过 H3 空载观察路径审批。录包脚本只观察已有发布者，不启动硬件或发送运动指令。

## 现场准备

1. 准备哑光平板和可移除刚性台阶。沿板面法向，台阶顶面四角都须高出板面 20 至 30 mm。台阶投影须在平板内。固定平板及测量基准，保留现场照片和独立量具原始记录。
2. 用独立量具在 `container_link` 下沿凸轮廓顺序测量平板和台阶顶面各四角，在 `truth.csv` 的 `plate` 和 `step` 行填写 XYZ，单位 mm。Z 相对容器原点，不减舱底。每行记录仪器与正的不确定度，超过 2 mm 警告，达到 5 mm 拒绝。每个面单独用四角最小二乘拟合，法向朝容器 +Z，角点离面误差不得超过该面的测量不确定度。禁止用被测点云拟合真值。
3. 确认 ROS 使用主机系统时间且关闭模拟时钟。必须有 LiDAR 自身的 PTP 诊断，按主机时间顺序导出 `ptp.csv`，建议至少 1 Hz。四列为主机 Unix 时刻 ns、锁定标志 1/0、雷达减主机的有符号偏移 ns、设备源 `livox_ptp:<设备序列号>`（序列号限字母、数字、下划线和连字符）。全程同一台设备。D555、`/clock_sync/master` 和消息到达时间不能替代。保留原始诊断，现场核对序列号与导出来源。
4. 每阶段安排批准路径的慢、快两档实测运动。只在允许人员进入时布置和移除台阶。手工标记和量具记录的真实性须现场独立确认。

## 被动采集

每个终端从仓库根目录开始，退出 conda，再运行以下命令。采集机需要 Humble 的 rosbag2 MCAP 插件。

```bash
source scripts/setup/env.sh
test -z "${CONDA_PREFIX:-}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export U1_OUTPUT_ROOT="$PWD/docs/status/evidence/PR-P0-6/u1"
cd scripts/g10_planes/lidar/fixture
session="$U1_OUTPUT_ROOT/capture-U1_001"
```

`bash record.sh` 仅预览。经现场审批后操作员执行 `bash record.sh --record U1_001`，同一 ID 不覆盖。脚本在录包前后保存 `/robot_description` 和 `/joint_states` 的 Humble `ros2 topic info --verbose` 输出。各话题须有唯一发布者，两次快照的节点、命名空间和端点 GID 须一致，描述发布者须为 `robot_state_publisher`。快照只能证明两次观测时的身份，现场还须排除中途更换发布者。

在另一终端逐窗记录主机系统时刻。以下两条命令分别在第一次观测开始前和结束后执行。

```bash
/usr/bin/python3 -B mark.py "$session" plate slow begin
/usr/bin/python3 -B mark.py "$session" plate slow end
```

同一录包内依次完成 `plate`、`step`、`removed`，每阶段先 `slow` 后 `fast`。在移除阶段确认只取走台阶。窗口不可重叠。首尾留足关节和 PTP 记录。每窗至少 3 帧完整扫描。在需要声明的每种距离和视角上重复观测平板内部、台阶顶面、周边平板及移除后的原位置，保留近距原始点。

按 Ctrl+C 结束录包，等候 `bag/metadata.yaml` 及结束快照写完。将独立实测值和时钟诊断填入会话内的 `truth.csv` 和 `ptp.csv`。另存现场外参、场景标定、雷达配置版本和原始测量资料到 `$session/calibration/`。冻结后禁止覆盖或重写输入。

## 离线核验

沿用上面的终端环境。读取 MCAP 需 Python `mcap`、PyYAML、NumPy、SciPy 和 Humble 消息及 CDR 反序列化库。输出目录 `check` 须未使用。

```bash
/usr/bin/python3 integrity.py "$session" "$session/bag" "$session/check"
sha256sum -c "$session/check/SHA256SUMS"
sha256sum "$session/check/SHA256SUMS"
```

将最后一条命令输出的 64 位十六进制摘要在会话外独立留存。复核时把该值传入 `U1_MANIFEST_SHA256`。下列命令把 JSON 单独写到检查目录。

```bash
/usr/bin/python3 qualification.py "$session" "$session/bag" "$session/check" \
  --manifest-sha256 "${U1_MANIFEST_SHA256:?}" > "$session/check/qualification.json"
```

- `SHA256SUMS` 绑定会话与 bag 目录顶层普通文件、`calibration/` 内全部文件以及 `check/result.json` 的绝对路径与内容。保留原路径。归档清单须完整，无符号链接。复核器核对文件集合和逐项摘要，重跑输入检查，评分后再次核对。省略外部摘要仍会校验清单，但无法识别输入与清单同时被替换。`check/scans.csv` 为诊断输出，不作为评分输入。
- 必需话题为 `/livox/lidar`、`/joint_states`、`/tf`、`/tf_static`、`/robot_description`、`/luggage/observation/lidar_points`。核对 CDR 类型、MCAP 分片和消息计数。要求恰好一份机器人描述。仅用原始雷达点评分。
- `livox_frame` 点为小端紧排 26 字节，XYZ 为 float32，偏移 0、4、8，line 为 uint8，偏移 17，timestamp 为 float64，偏移 18。点时为绝对 Unix ns，首点最早时刻与帧头误差 ≤512 ns，跨度 ≤130 ms。关节和帧头须在主机纪元（≥10¹⁸ ns），与 MCAP 记录时刻相差 ≤2 s。该检查只识别错用时间轴。
- PTP 须覆盖全部窗口，严格递增，间隔 ≤2 s，记录 100% 锁定。对全程与每窗（含两侧包夹样本）分别检查绝对偏移，默认 P95 ≤1.0 ms、最大值 ≤2.0 ms。`integrity.py` 的 `--ptp-p95-ms` 和 `--ptp-max-ms` 可配置，实际阈值随报告冻结。点时与生产去畸变一样直接按主机纪元使用。
- 关节顺序为 `elfin_joint1` 至 `elfin_joint6`，单位 rad。关节记录须包夹每个窗口的首尾，相邻样本间隔 ≤50,000,000 ns。50.000 ms 通过，50.001 ms、60 ms、73.1 ms 拒绝。只用完全落在左闭右开窗口内的扫描。逐点用整数 ns 差值线性插值，无外推。
- 复核展开 URDF 的固定关节与 `/tf_static`，核对六个转动关节与 `/tf` 的父子关系。从 `world` 到 `container_link` 的静态变换取逆，合成记录的六轴 FK 和传感器外参，将点变换到 `container_link`。不读取当前机器的标定，也不取最新 TF。

## 量化判定

`elfin.u1.qualification/1` 中 `cells` 列出 15 个组合及各自的六窗统计。斜距分箱为 [0.30,0.45)、[0.45,0.60)、[0.60,0.90)、[0.90,1.20)、[1.20,1.50] m。射线与板面法向的锐角分箱为 [0,30)、[30,60)、[60,90] 度。每窗报告最大绝对轴速的时间加权均值，每阶段须满足 0 < 慢速 < 快速。

本版采用以下可复核的空间和重复观测规则。

- 只取投影在平板内的回波。距板边不足 10 mm 的点单独报告，台阶及移除阶段还隔离台阶投影边界两侧各 10 mm。保留有符号法向残差，禁止按残差裁剪样本。台阶顶面用独立顶面真值，其余用平板真值。
- 每个待判表面须有至少 3 帧内部样本。绝对误差中位数 <5 mm、绝对 P95 ≤10 mm。按容器 XY 划分 10 mm 方列，同列同帧同线先取中位数，再将线 1 和 3 按采集顺序一对一配对，不复用。各窗报告线差。平板慢、快两窗分别需要至少 30 个独立内部列，每列至少 3 对，配对的两线各自也须满足平面误差门槛。
- 台阶窗同时检查顶面和周边板面。两区相对平板法向高度的中位数之差须为 20 至 30 mm，与独立实测高度相差 <5 mm。移除窗同时检查原台阶覆盖区和整块平板。原覆盖区任一内部列在至少 3 帧出现 ≥15 mm 的正高度即判残留，即使整体 P95 合格也拒绝。
- `FAIL` 表示输入无效或测得超限，`NOT_EVALUATED` 表示缺少速度组、窗口、内部样本或有效列对。每个组合独立判定。只有六窗均通过的组合进入 `qualified_envelope`。总判定 `PASS` 只覆盖该非空列表，拒绝或缺样的组合不得插值、外推或合并进包络。空包络中有超限则总判定为 `FAIL`，其余为 `NOT_EVALUATED`。输入检查仅完整时退出 0，量化器仅 `PASS` 退出 0。

工具不改变在线距离门、建图分辨率、去畸变参数或运动授权。
