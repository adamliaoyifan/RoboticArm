# P3 局部概率高程图 v0

读取单次预扫描的运动补偿缓存，输出候选高度及不确定性，供离线检查。与[雷达射线](../lidar/README.md)和[未知列](../prescan_rebuild/README.md)诊断共用本机归档。不启动 ROS 节点，不训练模型，不写 OCC，不签发位置。

## 复跑

在仓库根目录执行。archive 指向主树下的现场证据，输出必须为新目录。依赖系统 Python 3.10、NumPy、SciPy、Matplotlib、fontconfig 和 Noto Sans CJK。

```bash
source scripts/setup/env.sh
cd scripts/g10_planes/elevation
archive=$HOME/RoboticArm-master/docs/status/evidence/g7-prescan
out=$(mktemp -d "$archive/elevation-rerun-XXXXXX")
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -B -m pytest -q test_model.py test_probe.py
bash run.sh "$archive" "$out/a"
bash run.sh "$archive" "$out/b"
python3 -B verify.py "$out/a" "$out/b"
```

## 数据含义

输入哈希绑定在 build.py 和 run.sh。雷达原始点逐点 FK，深度按帧 FK。与之对照的 range.u8 采用不同的预处理和整帧位姿。只允许在同一静态场景离线比较。同一视角的高频观测不代表独立重复。上料或放箱后必须更换场景，不可跨事件汇聚。

1. P3 局部坐标为 container_link，数组按 [y,x] 存放，70×65，原点 (-0.745,-0.985) m，格宽 0.01 m。高度单位 mm，相对内底板 0.53 m。搜索带 660 至 860 mm 来自 PR1 参考面上下各 100 mm，不对高度向 760 mm 吸附。
2. 雷达用斜距 ≥0.6 m 的点，每帧每格取中位数。D555 对齐深度每帧每格至少 8 像素，光轴中位深度 600 至 6000 mm 为远距，260 至小于 600 mm 为近距。strict 仅让近距报告冲突，joint 在没有远距估计时纳入近距，加独立的 100 mm² 方差。两路相机分组互斥。
3. 每个传感器按整秒分块。至少 3 帧和 2 块。以块中位数的中位数为中心，保留相差 ≤10 mm 的帧。出现 3 帧带外高回波 (860,980) mm、至少 3 帧离群、充分采样后剩余不足 3 帧，或两传感器均值相差超过 10 mm 时保留冲突。保留帧仍需覆盖两个块。均值为各块中位数的等权平均。随机方差由帧高样本方差与 25 mm² 的较大者除以有效块数给出，分母封顶 4。按逆方差融合，再给总方差加入共享误差 9 mm²。3、5、10 mm 均是复现实验假设，须做外部标定。没有传播完整位姿协方差，无法识别全部多层表面。
4. strict.npz、joint.npz 的 mu_mm、variance_mm2、sigma_mm、low_mm、high_mm 为条件高程及 μ±1.96σ 模型带。缺测或冲突写 NaN。valid 仅代表能估计，conflict 代表观测拒用，均为假时证据不足。lidar、depth、near 前缀字段记录源估计和样本数，源方差尚未加公共和近距项。传感器位掩码 1 为雷达，2 为深度，3 为两者。occ_at 为高度下侧对应格，0 未知、1 空闲、2 占用、3 舱外、255 无估计。occ_above 仅查下边界高于或等于 μ+10 mm 且低于 980 mm 的占用，不验证全高净空。
5. probe.py 按物理交叠面积加权每格落在 H±5 mm 的正态概率，除以完整箱底面积。mass_H 是期望面积比例，conservative_mass_H 额外要求同格占用、无上方标记。两个量都不表示箱体稳定概率或实测接触率。H 取 755、760、770 mm。summary.json 给出原始统计和奇偶秒复测。奇偶秒高度差的合成方差扣除两份共享项。复测只描述两份子集各自能估计的交集，不代表真值。

原生地图恢复与直立候选对照见 [R1948 回放](../README.md)。

## S1 已持箱离线测高

在干净的 S1 测试树执行。输入为 S0 冻结的 1.2 × 1.2 × 1.58 m 空舱，格宽 20 mm。核对归档文件摘要、解码后的表面、状态、活动区和完整地图身份。输出目录必须尚不存在。使用同一版 O 的 Release 库，脚本不启动 ROS 节点。

```bash
export G7_UNDERLAY=$HOME/ADAM/g7-held-placement
archive=$HOME/RoboticArm-master/docs/status/evidence/g7-prescan
nice -n 15 bash scripts/g10_planes/elevation/run_height.sh \
  "$archive/held-S0-20261226/v2/inputs.json" "$archive/held-S1-$(date +%Y%m%d-%H%M%S)"
```

- 每个受控场景用同一个原生 `ObservationStore` 连续观测平板、25 mm 台阶、移除。每窗保存相机原始稀疏像素和深度、采集位姿、O 收据及帧摘要、原生表面和体素、来源、只读分层证据和独立评分。真值存放在相邻的 `*-truth.json`。人工标签只在已知身份的独立单件夹具使用，O 仅处理光学点。
- `build_height_evidence` 要求场景稳定起点至当前快照的完整回执。高度和射线坐标都在 container_link，单位为米。LiDAR 需要逐点时间、位姿与对齐到参考时刻的点一致。D555 采用曝光位姿、光轴深度及实测畸变模型。0.30 至 0.52 m 的原始近距旁路和不足 0.60 m 的雷达点只保留障碍与冲突证据。缺测格不生成高度。
- 分层先取帧内中位数，再按标定机位等权聚合。三次采集、两个独立机位和完整误差界是候选下限。区间包住各点，按最坏界加上传感器、外参、时钟、姿态和共模误差。跨层冲突、边缘、实例分界和未测孔洞不得跨越。分面只提议搜索位置，不能证明同一实例、承载、安全体积或放置许可。
- 受控 C01 至 C03 的中位偏差拟合传感器偏差，V01 至 V03 更换台阶方向和首个视角。两档模拟转位速度为 0.08、0.32 m/s，曝光时固定。全区域统计命中和冲突，距边缘 20 mm 内单列，内部每窗至少 30 个不同位置。按留验会话等权，绝对中位偏差 ≤5 mm、绝对误差 P95 ≤10 mm、区间覆盖 ≥90%、半宽中位 ≤10 mm。单次快照到证据目录 ≤10 s，预热一次后测五次。计时重复只衡量计算开销。结果见 `matrix/summary.json`。
- `held_fixture.observe_plate` 可提供 S3 受控单平板。显式设置 `absolute_error_m` 仅适用于理想时钟与精确变换，必须覆盖 1 mm 深度量化的半步长。现场 E1b 及任何没有逐帧出处的地图均保持未评估，不能使用夹具标定。

## E2 入口支撑面提名

`entry_layers.propose_layers(snapshot, heights=None, *, lower_thickness_m=None)` 在同一份只读 OCC 和可选 S1 `HeightEvidence` 上建立索引。坐标、法向和底高沿用 S1 的 container_link 系，位置与长度用米。数组按 [y,x] 排列。层号只在本次索引内有效。按 `by_xy[x, y]` 找所有层，按各层 `s1_indices` 回查原始观测。缺少 S1 时只保留占用列顶假设，标为 `OCC_ONLY`。没有占用顶面的列不贡献提名面积。

四邻域分层保留缺孔、实例边缘、同列多次回波和孤立高点。OCC 量化上沿最多跨一个体素拟合。S1 相邻估计相差超过半格且区间分离时分层，相差超过一格始终分层。可选的下方实例厚度按实例 ID 提供，以半厚度限制全层跨度，避免把相隔一层箱厚的面串起来。未使用手中箱体尺寸调整误差。Huber 拟合输出质心处高度、向上法向及每格观测减拟合的有符号残差。水平底高范围取各格上下界各自的最大值。原始高点、冲突和未决标记单独保留。斜面不旋转箱底。

`entry_layers.entry_window(index, center_xy_container=..., footprint=..., bottom_z_container=...)` 对水平底面逐格裁剪，返回窗口原点、相交层号及 0、10、20、30、40 mm 单向带的局部掩码与平方米面积。高于底面的原始高点始终排除。带宽、拟合和未决标记均无接触或放置授权。须由后续判据独立验证来源、承载和体积。现场 36 窗独立留验不足时带宽为 `not_evaluated`。

按 G7 入口选位计划的 RUN.md 第 1 节准备环境，用新目录运行以下命令。输出 `layers/*/layers.json`、`columns.npz` 和各窗口 `bands.json`、`bands.npz`。受控真值与观测分开保存。停用提名入口即可回退，OCC 和 S1 保持原样。

```bash
export ENTRY_OUT="$out"
/usr/bin/python3 -B -m pytest -p no:cacheprovider -q --tb=short "$elev/test_entry_layers.py" "$elev/test_model.py" --junitxml="$out/E2.xml"
```
