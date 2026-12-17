# G10 离线平面分析

首次使用先在工作区根目录运行 `colcon build --packages-select luggage_surface_geometry`。脚本自动加载当前安装。

## 只分析 R1948 的 OCC 快照

```bash
cd ~/RoboticArm-origin-master
./deployment_ws/scripts/plane_replay.sh --prescan-only
```

将 `--prescan-only` 放在首位。默认读 `~/robotarm_bags/g10-prescan-20261215-1759`，支持 `--reference` 和 `--out`。脚本校验快照摘要和 G10 几何，直接读取随快照保存的 `surface.npz`。此入口不编译体素扩展，不读 MCAP，不调用规划。完整精度的原生 checkpoint 恢复、实测箱底覆盖和 E05 生产放置对照另见 [R1948 验证报告](../../../docs/status/evidence/g10-planes-r1948-20261216/RESULT.md)。

每次会生成新目录。查看 `overview.png` 的高度、面片和残差，虚线框是历史窗口 `c012_058_f0_h0`。高度是离 ULD 内底板的米数。非占用列保留 NaN，单用该字段无法区分空闲列和未知列。平面参数 `abc_m` 满足 `z = a*x + b*y + c`，XY 是 container_link 中的米坐标，Z 是相对内底板的米坐标。栅格在 `maps.npz` 中按 [y,x] 排列，以 `labels` 为准，0 表示无面片。

1. 在整格高度上做 9 × 9 局部最小二乘拟合，至少 16 个测量值，倾角不超过 12°，局部垂向 RMS 不超过 5.5 mm。用四邻接连通至少 100 格的区域，允许相邻列顶相差一层。
2. 各区域以同一轮开始时的标签向外生长，最多四轮。新格必须有占用顶面，贴合该面且紧邻同一高度或相差一层的已分配格。多个区域同时争用的格子留空。
3. 每个区域比较一个斜面与一条直线分开的两个水平面。沿 18 个物理方向搜索，每侧至少 100 格。两侧均高差至少 8 mm，且总平方误差降低超过 10% 才切分。切分后重新检查连通性并整体拟合，每个区域至多切一次。峰谷差只记录。短坡、多个台阶、软包外形和尺寸不足的面仍可能被误分。这些参数只用于几何诊断。
4. 将固定 XYZ 按四个旋转和对应镜像重排，再还原到原坐标。`trace.json` 核对八次局部筛选、标签、残差、拟合参数和缺测格。一次快照内按面积和物理位置排序，编号不跨快照沿用。

以下命令运行独立回归用例。

```bash
source scripts/setup/env.sh
python3 -B deployment_ws/scripts/plane_replay/test_grid_planes.py -v
```

## 从 Livox 录包重建

在 Orin 的 `~/RoboticArm-origin-master` 运行。无需启动 `acceptance.sh`、Web Lite 或 ROS 图。脚本使用本机 Humble 和工作区已编译的 `uld_occ_observer` 消息。首次运行用 g++、Python 开发头和 pybind11 编译几何模块，缓存到用户缓存目录。Python 依赖 NumPy、SciPy、OpenCV、PyYAML 和 Matplotlib。

```bash
cd ~/RoboticArm-origin-master
./deployment_ws/scripts/plane_replay.sh
```

输出行 `Viewer` 给出可在本地打开的 `file://` 地址。页面内嵌数据，支持悬停、点击、方向键、面片选择和六个图层。不会启动服务器。每次自动创建独立结果目录，可用 `--out` 指定尚不存在的目录。

加 `--verify` 会重建奇偶帧、前后半段、成功回执子集和倒序数据，做五次内存回放、栅格反序检查与合成对照。

```bash
./deployment_ws/scripts/plane_replay.sh --verify \
  --bag "$HOME/robotarm_bags/all_topics_20261215_175024" \
  --reference "$HOME/robotarm_bags/g10-prescan-20261215-1759"
```

这两个路径是当前默认值。入口针对 G10 的 MCAP 目录、完整六轴 TF 样本、现场消息格式和 R1948 参考包。不要将其他场景的坐标系和历史候选框套用到这里。

## 读取输出

- `index.html` 可交互检查。实测高度和预扫描高度使用相同色标。回波数对应选中的主高度层。
- `overview.png` 展示实测高度、面片和残差。`consistency.png` 在验证模式下比较两种拆分的历史框主面片。
- `planes.json` 按栅格数降序记录法向量、平面常数、中心、倾角、垂向 RMS、实测峰谷差、去倾斜后的残差范围及轮廓。平面方程为 `normal · [x,y,z] + d_m = 0`。编号仅在当前快照有效。
- `maps.npz` 使用 `[y,x]`，197 行、149 列，格宽 0.01 m。XY 采用 `container_link`，左下角为 `[-0.745,-0.985]` m。Z 相对 0.53 m 底板。轮廓按格心的 `[x,y]` 下标保存，孔洞和有效区域以标签栅格为准。高度缺测值为 NaN，未分配标签为 0。主层高度来自真实回波均值，几何拟合使用同层的实测 XY 均值。`last_update` 从 1 起计，指主层最近一次更新的回放序号。
- `trace.jsonl` 对应各输入帧。`frames.npz` 保存舱内原始坐标、每帧切片、时间、TF 矩阵和回执。矩阵输出为 `container_link` 绝对坐标，缓存点已减去底板高度。`updates.csv` 从 0 起计。
- `manifest.json`、`input.json`、`result.json` 和 `progress.json` 记录来源、计时边界、版本与中间结果。`checks.json` 与 `controls/` 在验证模式生成。

## 实现范围

[ETH 高程平面分解](https://github.com/leggedrobotics/elevation_mapping_cupy/tree/main/plane_segmentation) 的滑窗、连通区域和轮廓提取，以及 [VoxelMap](https://github.com/hku-mars/VoxelMap) 的体素增量平面建模是设计参考。本目录独立实现了适合该 ULD 栅格的子集。没有接入完整的上游 ROS 栈、自适应八叉树、概率位姿协方差、凸区域分解或运动规划。

1. 从 MCAP 读取 `/luggage/observation/lidar_points`。这路点云已在采集时过滤。离线 TF 按消息头时间插值，要求完整包围且间隔不超过 120 ms。没有逐点运动补偿。按现场 ULD 斜壁和舱顶裁剪。参考包仅提供坐标几何、观察配置和显示用高度图。不会用旧图补点或修正新图。
2. 按 10 mm 三维体素增量维护样本数、实测 XYZ 之和、Z 平方和及帧范围。每个 XY 柱在候选层上下两格内寻找回波最多的高度簇。至少 3 个回波且跨帧才发布主层。仅重新统计变化的柱，分割在快照上执行。静态累计不处理搬走箱子后的旧回波。
3. 在主层离散度不超过 11 mm、远端竞争峰回波比小于 0.4 的格子上，用 5 × 5 窗口作局部回归。至少 8 格，局部倾角不超过 12°，局部垂向 RMS 不超过 4.5 mm。四邻接格高度差不超过 6 mm 才连接。至少 100 格的区域用三维协方差最小特征向量重拟合，记录整片垂向残差和边界。阈值只供本原型检查，不是现场支撑阈值。
4. 主高度簇可能低于最高回波。相近双层可能混入同一簇。离散度描述重复观测波动，尚未校准为误差界。峰谷差只记录。未观测区域不补齐，平面面积不代表真实接触面积。在线 OCC、碰撞检查和支撑判定均未接入或改写。
