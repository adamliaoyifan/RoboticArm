# 物理仿真现状、阻塞归因与研发策略评估

本文整理自 2026-12-18 22:16 至 2026-12-19 00:26 的实测核查与架构讨论，覆盖物理仿真现状、阻塞分类、提速投入评估、OCC 感知与模型接口顺序，以及 Isaac Lab、MuJoCo、Gazebo 和 Newton Kamino 的分工选型。文档定位为说明与决策记录，不修改仓库配置、验收门槛或既有计划。

## 一、物理仿真现状与分支状态

### 1. 主线与仿真分支已深度分叉

实测 `master` 停留在 2026-12-15 19:34 的 `56b1c3ec`，当前默认仿真仍是 Gazebo。`master` 目录内没有 `src/luggage_newton`、`src/luggage_sim_runtime` 和 `research/newton_scene`，且主工作树存在 3028 个未提交变更或删除。

所有活跃仿真分支均从 `56b1c3ec` 线性演进，`master` 侧新增提交数为 0。各分支与主线的距离如下：

| 分支 | 最新提交与时间 | 领先 `master` 提交数 | 当前用途 |
|---|---|---|---|
| `sim/newton-strict` | `c3f503f2`，12-17 08:02 | 208 | Newton 主线候选基线 |
| `feat/chain-a7` | `d6e83a19`，12-17 12:37 | 212 | 阶段 A7 生产候选 |
| `feat/chain-load` | `c8bf22f2`，12-17 15:48 | 218 | 链路复核与三后端资源载荷记录 |
| `feat/sim-chain-dev` | `4d1a5a42`，12-19 00:21 | 235 | 多箱仿真链路开发，拆分开发检查与计时，隔离真值来箱拾取、OCC 连通高度追溯与多箱接触隔离 |
| `feat/lidar-policy-replay` | `76fe5258`，12-18 00:18 | 259 | 两箱 LiDAR 观测与策略离线回放 |
| `feat/contact-capacity` | `5f1bdbc8`，12-18 23:06 | 506 | 三后端接触物理修复与多箱容量研究 |

仿真分支不是独立外挂。从 `master` 到 `feat/chain-load`，变更已覆盖 69 个核心业务文件（新增 2655 行，删除 155 行），涉及 `src/luggage_decision_core`、`src/luggage_planning`、`src/uld_occ_observer`、`src/luggage_perception`、`src/luggage_msgs` 和 `src/luggage_description`。现在如果回到 `master` 直接开发规划或感知功能，后续合并必然在核心包产生大面积冲突。

### 2. 实时运行态与 Codex 任务状态

2026-12-18 23:47 实测 Paseo 代理与进程状态，主机上只有 1 个 Codex 代理仍在运行，没有残留的 Gazebo、Isaac 或 MuJoCo GPU 计算进程（显存 489 MiB）：

- 运行中的协调代理 `4280c11a`（`codex/gpt-6.3-astra`）正在 `/tmp/elfin-sim-chain-dev`（分支 `feat/sim-chain-dev`）调试多箱闭环。此前已跑过 MuJoCo 双箱 `mj3`（451.4 s，PASS）、`isaac1`（第 21073 步 `uld` 与 `mid360_mount_frame` 碰撞，FAIL）和 `newton1`（检测超时，FAIL）。23:45 提交 `ee9a9d6e` 新增 `truth_pickup.py`，用活动网格和真值位姿替代 RGB-D 视觉取箱并保留 LiDAR OCC 和吸附检查，随后至 00:21 又推进至 `4d1a5a42`，补齐 OCC 高度连通分量与策略支撑对比、PhysX 视图释放以及将已落稳箱体移出当前持箱接触计数。
- 子代理 A（`205f626f`，`/tmp/elfin-contact-capacity`）已于 22:26 完成 `mj-slice@38eb9e19` 并空闲。
- 子代理 B（`bd86aeaf`，`/tmp/elfin-lidar-policy-replay`）已于 16:52 空闲。
- 只读复核代理 `7fcab86e` 已完成对 `feat/sim-chain-dev` 的审查，指出多箱 `contacts` 为全场景求和导致第二箱起吸附支撑判据恒真、`mj1` 入口补扫实交未定因，以及外层超时默认翻倍等风险。

### 3. 生产单箱闭环与离线多箱容量实测摘要

- 生产单箱闭环（依据 `/tmp/elfin-contact-capacity/plans/2026-12-17-chain-123-verification.md`）。Newton 候选 `d6e83a19` 在默认每侧 10 mm 包络下，`fixed/C1` 发生 `HELD_PAYLOAD_COLLISION`，`fixed/C2`、`C3`、`C5ms` 通过。改用保守包络 `attachment_local_45_35_5.yaml`（尺寸增加 90 mm、70 mm、10 mm）后，10 ms 连续三次和 5 ms 一次全部通过，但不能替代默认组签收。跨后端对照中 `fixed/mj-cycle`（307.0 s）、`fixed/gazebo-survey`（291.8 s）和 `fixed/isaaclab-conservative`（316.4 s）各自通过执行门槛，而 `fixed/gaz-cycle`、`fixed/isa-cycle` 和 `fixed/isaaclab-survey` 失败。
- 离线多箱基线（90 项矩阵，8 kg 带轮真实 STL，末 2 秒逐体净载荷误差门槛 1 N）。仅 30 项达到静载要求，86 项达到线动量通过。5 ms 与 10 ms 静置穿透峰值，Newton Kamino 为 9.42 mm 和 47.25 mm，MuJoCo 为 0.60 mm 和 2.26 mm，PhysX 两档通过。空舱四组随机顺序重排落稳下界，Kamino 为 12、8、7、5 箱，Isaac Lab 为 5、5、5、4 箱，原版 MuJoCo 为 0、0、0、0 箱。
- 接触攻关门禁（`feat/contact-capacity`）。`F0` 仅故障检出通过，`F1` 与 `F2` 均未签收，`F3` 安装闭环与 `F4` 真实容量均处于 `BLOCKED`。最新 `mj-slice@38eb9e19` 将 MuJoCo 10 ms 九箱完整进程中位耗时压到 7.420 s（5 ms 为 13.563 s），但 `F2M_gate` 仍为 1。

## 二、当前 `BLOCKED` 原因分类

现有阻塞由五类不同根因叠加而成：

| 类别 | 具体阻塞原因 | 受影响阶段 |
|---|---|---|
| 1. 物理求解器接触与动力学失真 | Kamino 支撑丢点且真实多箱 9000 步中有 5503 步未收敛，轮端偏载全候选仍超重 3.60 N，10 ms 同输入重放存在通过与失败分叉，PCM 单步耗时 1.214 倍超 1.20 预算。MuJoCo 研究版原面全矩阵通过，但烘焙凸图仍 6 FAIL、2 UNKNOWN，倾覆留有 0.187 mJ 净增能。PhysX 本机插件 5 ms 丢摩擦槽导致 19 步线冲量超限，公开 CPU 夹具修复后仍留扫掠 `UNKNOWN`、单凸包失败与原点 float 量化分离承载（+59.6 nm）。 | `F1`、`F2`、`F3`、`F4` |
| 2. 闭源插件与安装态边界未打通 | PhysX 修复仅运行在公开 CPU SDK 5.6.1 夹具，无法编入本机闭源 Kit 插件 107.3.26，安装版 `isaaclab_world` 仅支持单箱且缺逐对接触报告（见 `/tmp/elfin-contact-capacity/research/newton_scene/px561/ISAAC_COMPAT.md`）。MuJoCo 原面接触与加速仍在隔离研究 worker 中，未接回安装态 `mujoco_world`。 | `F2-I`、`F2-M` 安装资格、`F3` |
| 3. 默认规划包络与真实凸出件碰撞 | 默认每侧 10 mm 包络下，10 ms 单箱在 `A5 C1`、`A6 C1`、`A6 C3`、`fixed/C1` 与 `dual25` 反复出现持箱碰 ULD 入口。契约禁止通过调大默认包络或放宽阈值换取签收。 | 阶段 A、合入 `master` |
| 4. 多箱传感闭环与视觉、雷达缺口 | 在线双箱仅验证地板同层交接，二层叠放 `Cstack` 释放后末窗载荷超限 30.073 N，`dual15` 缺 RGB 采集回执。`isaaclab` 出现检测超时与补扫取消超时。RTX 相机与雷达（`R0` 到 `R7`）停留在预研。`feat/lidar-policy-replay` 缺实机配对与正式准入。 | 多箱闭环、`R0` 到 `R7`、`F3` |
| 5. 验收门禁与分母死锁 | `F2-N` 与 `F2-M` 的性能比门禁要求对照物理合格的 legacy 基线，但 legacy 自身在 11 冷帧和 10 ms 静置物理失败，导致无合法分母而强制拒签。A0 因 C1 碰撞缺三轮基线。A6 与阶段 A 仍缺操作者人工签收。 | 所有正式签收 |

## 三、当前状态能否开展仿真开发与算法验证

可以开展上层算法开发与验证，但必须按验证目标区分可信边界：

- 当前可直接开展且结果可信的工作。利用 `feat/newton-payload-stack` 或 `feat/chain-load` 的离线真值入口 `capacity_truth` 迭代多箱排序、可达性与抓取绑定（已能连续认证并落稳 12 到 15 箱、最高 4 层）。利用 `feat/chain-load` 单箱闭环配合保守包络调试端到端流程，或切回默认包络定位 `fixed/C1` 碰门根因。利用 `feat/lidar-policy-replay` 离线同世界重放快速迭代 OCC 地图、箱顶判向与 Prepare 决策。利用 `master` 现有 Gazebo 跑多箱上层逻辑临时对照。并行推进不依赖仿真的实机只读验收 `P0-1` 与新内核预览 `P0-5`。
- 当前不能依赖仿真下结论的工作。多箱叠放的严格物理稳定性与极限装载容量 `F4`（三大引擎在带轮多体接触上均未过 `F2`，瞬时载荷尖峰会把正常箱判停）。强依赖真实材质反光和 D555 双目深度误差的视觉鲁棒性。跨后端实时性能定级或替代 Gazebo 的正式签收。

## 四、资源投入评估：为什么不应继续重投离线物理提速

### 1. 生产全链路耗时瓶颈不在物理步进

直接拆解 `docs/status/evidence/chain-123` 中三个后端已通过的单箱生产运行记录（单轮实测，未做五对配对，阻塞步内部未做函数级火焰图剖面）：

| 运行目录 | 引擎 | 总墙时 | 步数与实时率 | 步长中位数 | 超 20 ms 步数与累计耗时 | 相机渲染累计与中位数 |
|---|---|---|---|---|---|---|
| `fixed/C2` | Newton | 327.4 s | 20791 步，0.64x | 10.40 ms | 2264 步，117.7 s | 3118 帧，171.5 s，中位 57.9 ms |
| `fixed/mj-cycle` | MuJoCo | 307.0 s | 19898 步，0.65x | 10.43 ms | 2130 步，108.0 s | 2984 帧，189.0 s，中位 63.8 ms |
| `fixed/isaaclab-conservative` | Isaac Lab | 316.4 s | 19576 步，0.62x | 10.37 ms | 2025 步，109.6 s | 2936 帧，166.1 s，中位 57.6 ms |

逐核对 `steps.jsonl` 与 `lidar_frames.jsonl` 证实两件事。第一，三个引擎跑完单箱全链路的实时率几乎一致，都在 0.62x 到 0.65x。第二，普通步受 10 ms 实时时钟节拍限制，而每隔 10 步在 10 Hz LiDAR 帧发布前一步（`seq % 10 == 9`）都会固定停顿 50 ms 到 60 ms，合计消耗 108.0 s 到 117.7 s，占步进总墙时约 37%。即使把离线物理步进耗时压到 0 ms，生产全链路仍然接近 300 s。

### 2. 离线微优化的前提已失效

`feat/contact-capacity` 在 12-18 连续八轮对 MuJoCo 隔离原面 worker 提速，10 ms 九箱已快于实时（7.420 s），但 `F2M_gate` 每一轮都保持为 1。失败原因是 legacy 分母无效、烘焙凸图未通过、以及代码尚未接入安装态，继续抠 5 ms 离线速度无法改变门禁结果。

### 3. 建议的资源分配比例

建议立刻冻结 `F2-M` 的 5 ms 离线微优化、公开 CPU PhysX 补丁和 RTX 渲染开发，在未来一到两周按如下比例重排投入：

- 40% 投入实机只读验收与规划 P0 问题（`P0-1` 至 `P0-5`，包括默认包络碰门、入口可达性、抓取绑定、J6 终点偏差与多箱 OCC 判向）。
- 35% 投入单一选中后端的工程收口与合入 `master`（修复失效分母门禁、完成安装态接线、清理 3028 个脏改动与历史 worktree）。
- 15% 投入全链路真实耗时瓶颈（剖析 `seq % 10 == 9` 的 50 ms 到 60 ms 停顿，在无头评估中解绑 10 ms 实时节拍并避免渲染未被事件感知消费的空闲帧）。
- 10% 维持单引擎 10 ms 物理回归，停止跨三引擎同步攻关。

## 五、第一性原理顺序：基建、传统链路、OCC 表达与训练环境

### 1. 推进顺序

按接口与数据结构优先的原则，正确顺序不是“先把三引擎重型仿真做到完美”，也不是“回到旧 `master` 继续开发”，而是分三步收口：

1. **最小基建收口，先结束分叉**。把一套可运行单箱和基础双箱闭环、带独立审计的仿真主线合回 `master`，不以 `F2` 三引擎次微米签收和 RTX 渲染为合入前提，让规划、感知、策略重新共用同一棵代码树。
2. **先完整跑通传统方案与实机只读，再冻结模型接口**。传统链路是学习模型的执行底座与安全过滤器，模型无权跳过支撑率、未知区阻挡和六段运动认证（见 [POLICY_PLAN.md](../research/packing_newton/POLICY_PLAN.md)）。空舱混装五组实测中，全部首停均来自入口碰撞、逆解超时、抓取绑定为 0（组 4 第 7 箱 818 个几何位无可用抓取）或关节终点偏差（见 [2026-12-15-occ-closure.md](2026-12-15-occ-closure.md)），这些问题不能靠换排序模型修复。独立仓 `elfin_e2e` 的 H-rloo-v12 也已证明，脱离线上契约抢跑模型接口会导致检查退出码 3（见 [packing_learning README](../research/packing_learning/README.md)）。传统基线跑通期间，只做低侵入的决策窗口落盘（记录连续高度、状态掩码、全部候选与规划拒绝原因），看清真实瓶颈再定模型输入。
3. **把训练环境与验证仿真解耦**。全链路 ROS 仿真单箱耗时约 300 s，按 10 箱一轮估算，1 万轮采样需要约 9.5 个 GPU 年，绝不能拿全链路 ROS 仿真做强化学习主循环。训练环境应当是无 ROS、无 6 轴逐毫秒控制器、无 RGB-D 渲染的批量决策推演层，与验证仿真共享同一份几何与规则契约。

### 2. OCC 30 mm 高度差归因与模型输入设计

同一箱面在 OCC 中出现最高 30 mm 高度差，首要工作是在地图层消除量化伪差，而不是让神经网络硬背伪台阶：

- 生产自适应仿真使用 20 mm 体素栅格，历史 `surface_map_2d` 取最高占据体素上表面，跨边界即可产生 20 mm 量化台阶，叠加斜射噪声或陈旧高格即达 30 mm（见 [cargo_grid.md](../docs/architecture/cargo_grid.md)）。
- 实测 `occ1215` 组 4 第 4 箱同一快照切换至连续实测端点 `ReadMeasuredTop`（`measured_top_z_container`）后，箱顶匹配列数从 73 提升至 258（总计 400 列）。

模型输入既不应用单通道普通高程图（会把已知箱顶、未知遮挡、噪声边缘和已知地板混成同一浮点数），也不必一开始做重型三维全分布概率高程图。推荐采用轻量多通道统计图，表达均值、离散度与可观测性：

| 通道 | 含义与来源 | 作用 |
|---|---|---|
| `z_meas` | 连续实测顶面高度 `measured_top_z_container` | 消除 20 mm 体素台阶 |
| `z_spread` | 局部高度离散度，或保守体素上沿与连续高度差值 | 显式传递剩余的真实平整度与边缘误差 |
| `obs_state` | 已知地板、已知箱顶、未知遮挡、舱外独热掩码 | 禁止模型把遮挡盲区当成可放平面 |
| `bearing_mask` | 可选，传统层给出的可承重与已定朝向标记 | 对齐上层叠放的硬准入条件 |

### 3. Isaac Lab 训练平台是否需要传感器，以及是否只需物理真实

- **训练主循环不需要 RGB-D 图像，也不需要逐帧全量 RTX LiDAR**。RGB-D 只服务于来箱检测与抓取点提取，不进装箱策略。开启 Isaac Lab RTX 相机稳态显存达 3.24 GiB，会拖垮并行训练吞吐。全量射线模拟只留在验证和误差标定层。
- **训练平台绝不能只追求物理引擎真实**。物理引擎只决定箱体落稳转移，而策略迁移到实机还依赖三项一致性，即带 20 mm 离散化、遮挡未知区与测量噪声的 OCC 观测分布，同源的 ULD 斜壁、碰撞包络与入口可达性掩码，以及与线上一致的特征和单箱可见性契约。
- **兼顾速度与一致性的工程做法**。在 Isaac Lab 训练环境内复用同一份 `container_geometry` 和 `luggage_decision_core` 准入与可达性掩码，并用从真实入口扫描视角出发的快速体素视线可见性计算生成含盲区的 20 mm 占据图，叠加由实机 `P0-1` 和高保真 LiDAR 仿真标定出的尺寸、位姿与高度噪声随机化。

## 六、引擎选型：Isaac Lab、MuJoCo、Gazebo 与 Newton Kamino

### 1. 推荐收敛为双引擎分工

在明确 Isaac Lab 为并行训练必选项的前提下，建议收敛为 **Isaac Lab 负责并行训练，MuJoCo 负责闭环与 Sim-to-Sim 验证，短期以 Gazebo 作临时过渡并随后退役**：

| 引擎 | 推荐角色 | 核心依据 |
|---|---|---|
| Isaac Lab（PhysX） | 并行训练平台（10 ms 无 ROS 批量化） | 具备成熟的 GPU 并行训练生态，离线 10 ms 静载误差 5.0 N 到 13.2 N 且确定性高。未来需要真实材质视觉测试时，也可在同一 Kit 生态内按需打开 RTX 相机。 |
| MuJoCo | 主力验证与 Sim-to-Sim 交叉验收（10 ms） | 与 Isaac Lab 复用同一套 `luggage_sim_runtime`、ROS 时钟桥、LiDAR OCC 与 `accept_simulation.py` 审计。启动 13.9 s，显存 1.83 GiB。研究版 `0fc7acf8` 加 `38eb9e19` 已通过真实 STL 原面全矩阵且 10 ms 九箱 7.42 s，源码全开放可查。与 PhysX 构成独立求解器交叉验证。 |
| Gazebo | 合入前的临时多箱对照，随后退役 | 今天在 `master` 即可跑 5 到 12 箱上层逻辑对照，但启动慢（36.1 s）、存在 `gz_ros2_control` 与孤儿桥接风险、与 Isaac Lab 零代码复用且缺严格接触审计，不再投入新开发。 |

MuJoCo 成为主力验证环境前，只需补完两项具体收口，即将 `F2-M` 10 ms 原面接触接回安装态 `mujoco_world`，以及补齐逐箱物理审计、验证 `4d1a5a42` 多箱接触计数修复并定因 `mj1` 入口补扫实交。

### 2. 跨引擎不需要追求物理逐帧一致

MuJoCo 与 Isaac Lab **不需要也不应该追求逐帧轨迹和逐牛顿接触力一致**：

- 必须 100% 一致的边界。坐标系、ULD 与斜壁几何（见 [container_geometry.md](../docs/architecture/container_geometry.md)）、箱体尺寸与质量惯量、60% 支撑与包络规则、OCC 观测口径和策略输入输出契约。
- 允许差异的边界。两个求解器之间的毫米级落稳位移、亚度级倾角和接触力分布差异。适度的跨求解器差异反而能筛掉只对 PhysX 有效的脆弱策略。
- 各自必须满足的底线。单个引擎自身不能出现反物理假象，即静置不深穿透、不悬空提前受力、不无故瞬时失载误停，倾覆与滑移定性正确。跨引擎比较以装入箱数、零碰撞率和落稳通过率等统计指标为准。

### 3. Newton（Kamino）与 PhysX 的差别及 Kamino 定位澄清

**仓库目前尚未正式决定弃用 Newton Kamino。** 主线计划 [2026-12-15-newton-integration.md](2026-12-15-newton-integration.md) 与当前活跃分支仍保留 Kamino 作为主候选，共享桥接包 `src/luggage_newton` 也仍承担三后端共用的机械臂运动学与间隙计算。

两者在本仓的核心实测差异如下：

| 维度 | Newton（1.6.1、Warp 1.17、`SolverKamino`） | PhysX（Isaac Lab 2.3、Kit 插件 107.3.26） |
|---|---|---|
| 开源与可改度 | 全开源 Warp 内核，可直接修改接触与求解器代码 | 工业级成熟引擎，但本机 Kit 插件闭源，无法加载本地 5.6.1 源码补丁 |
| 动态箱体几何 | 动态箱直接使用原始三角网格 | 动态箱为单凸包 `convexHull`，会填平轮槽 |
| 静置与收敛 | 5 ms 与 10 ms 静置穿透峰值 9.42 mm 与 47.25 mm，9000 步中 5503 步未收敛，10 ms 同输入重放存在分叉 | 两档静置通过，同输入确定性高，10 ms 载荷峰值误差 5.0 N 到 13.2 N，但 5 ms 存在摩擦槽丢失 |
| 离线 GPU 负载 | 2、6、15 箱整卡 GPU 均值分别为 27.0%、78.9%、93.1% | 2、6、15 箱 CPU 离线档整卡 GPU 仅 0.7% 到 1.1% |

停止并行投入 Kamino 只是在“必选 Isaac Lab 训练且再选 MuJoCo 做验证”前提下的收敛建议，因为 Kamino 在训练生态上不如 Isaac Lab、在原面接触成熟度上当前落后于 MuJoCo 研究版，同时维护三套求解器成本过高。唯一值得保留 Kamino 而放弃 MuJoCo 的情形，是不愿花时间将 MuJoCo 原面接触接回安装态，只想最快把 `feat/chain-load` 现有单箱与基础双箱链路先合入 `master`，并接受 Kamino 当前的多箱静载缺陷。

## 七、数据复核命令

以下命令可在仓库根目录重新核对本文引用的分支距离与单箱阶段耗时：

```bash
# 核对各仿真分支与 master 的提交距离
for b in sim/newton-strict feat/chain-a7 feat/chain-load feat/sim-chain-dev feat/lidar-policy-replay feat/contact-capacity; do
	printf "%-26s %s\n" "$b" "$(git rev-list --left-right --count master..."$b")"
done

# 核对 master 与 feat/chain-load 在核心包上的文件差异统计
git diff --stat master..feat/chain-load -- src/luggage_decision_core/ src/luggage_planning/ src/uld_occ_observer/ src/luggage_perception/

# 核对 chain-123 单箱生产运行的步长分布与超 20 ms 停顿占比
/usr/bin/python3 -c '
import json, statistics
for name in ["fixed/C2", "fixed/mj-cycle", "fixed/isaaclab-conservative"]:
	base = f"docs/status/evidence/chain-123/{name}/world"
	prev, dt = None, []
	for line in open(f"{base}/steps.jsonl"):
		t = json.loads(line)["received_ns"]
		if prev is not None:
			dt.append((t - prev) / 1e6)
		prev = t
	gt20 = [x for x in dt if x > 20.0]
	print(name, f"n={len(dt)} wall={sum(dt)/1000:.1f}s med={statistics.median(dt):.2f}ms gt20_n={len(gt20)} gt20_s={sum(gt20)/1000:.1f}s")
'
```
