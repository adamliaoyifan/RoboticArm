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
