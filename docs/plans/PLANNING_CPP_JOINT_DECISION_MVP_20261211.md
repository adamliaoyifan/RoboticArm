# 独立 C++ 联合规划模块 MVP：冻结架构与影子验收方案

- role: eng
- agent: codex
- status: frozen
- generation: 1
- date: 2026-12-11
- baseline_commit: 10e15914
- product_baseline: a93755853b7717cfdee52a8b052cbd41e736c9cf
- baseline_closure_sha256: 017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32
- scope: 仅冻结方案；本轮不实现、不构建、不运行 MVP，不接管生产执行

## 1. 用户裁决与本次路线变更

本计划取代 P0-A closure addendum 第 5 节原拟开展的 Python Line 2 / Line 3 加速。暂停对旧 `placement_frontier.py`、`frozen_scene.py` 的结构性重构。旧链作为冻结对照运行，不为满足新指标修改其预算、策略或认证。

用户已明确：

| 项目 | 冻结要求 |
|---|---|
| 决策对象 | 可见缓冲区最多 5 箱，自由选择其中下一箱 |
| 箱位目标 | 最终装载体积/空间利用率优先，接近时优化搬运动作 |
| 摆放方向 | WDH/DWH 两种占地类别；保持来料朝上面；有向 yaw 0/90/180/270°分别保留 |
| 既有箱子 | 不取出、不移动、不重排 |
| 搬运倾角 | 全部载箱阶段箱体朝上法向相对世界竖直方向 ≤10°，用户本轮明确确认 |
| 响应时间 | 完整已验证方案争取 ≤5 s，必须 ≤10 s；包括场景准备、运动生成和原生认证 |
| 原型范围 | 航空行李 20–32 寸为业务背景；输入用实际/夹具声明的 WDH，不由英寸标签补尺寸 |
| 载荷 | 用户暂不要求称重、重心、吸附力矩与保持力建模；50 kg 仅背景，不宣称吸附认证 |

“内核”是普通 C++ 算法库/进程，不是操作系统内核。本计划不承诺全局最优或未经试验的速度提升。

## 2. 安全底座与适用范围

P0A_base 已由 `PLANNING_P0A_GEN2_CLOSURE_20261211.md` 在授权 Gen-3 规则下闭合。Gen-2 五组完整结果继续按原字节继承，**本轮及本计划的单场景对照均不重跑这五组基线**。原生六段认证、实际 ≤10 ms 采样、原始请求/响应证书哈希、24 对工具↔臂杆 ACM fail-closed 保留。

旧基线本身不满足新 10° 姿态约束：seed2 最大倾角 163.877°，B2 148.877°。这些是新模块要解决的行为，不得通过修改旧轨迹、替换旧指标或把旧模型放宽来消除。原始 42 条 shared test debt 继续披露，基线资格不等于全仓测试全绿。

全部本轮冻结场景使用历史 **2.01 m** 几何。不得混入当前部署 2.117 m，不启用 Atlas，不挂 resources overlay，不启动 Gazebo/实机，不写主 `src/` 或 `install/`。MVP 的最终生产接入仍归 `PrepareJointOperationV2 → ExecuteJointOperationV2` 单一执行入口，影子工具不能直接驱动控制器。

## 3. 输入/输出与所有权

### 3.1 输入 `DecisionRequestV1`

一次请求不可变地绑定：request/observation ID、几何和机器人模型 SHA、场景/ACM/附件版本、当前原始六关节值、货舱 TF/hull、同源体素占用和观测支撑、最多五个带 ID 的箱子及其观测接触域。

每箱有 measured WDH、世界取箱位姿、合法吸盘接触区域和允许工具朝向。不能只传一个箱顶中心、不能由型号或历史放置坐标伪造生产观测。预测未来状态独立于当前已观测状态，禁止写入生产 cargo 权威数据。

### 3.2 输出 `DecisionResultV1`

- 所选 `box_id`、container-ABSOLUTE 的 settled 箱体位置和四元数；尺寸字段只表示尺寸。
- `pick_contact_offset_box_m`：箱体局部坐标下接触点相对几何中心的 XYZ；水平顶吸的 Z 来自实际接触面，不能默认为 0。
- 完整 `box_from_tool` 刚体变换；工具朝向与接触偏置必须一起给出，不能把接触点冒充 TCP。
- 六段原始关节路径、时间参数、scene/model/attachment identity、实际线缆证书 ID、10°姿态检查结果。
- 终态 `PLAN_READY` / `NO_CERTIFIED_PLAN_WITHIN_DEADLINE` / `INPUT_INVALID`；数值 IK 失败/超时不能输出“整个箱位不可达”的证明。

同一抓取必须同时满足 pickup 和 release 的 `world_from_tool = world_from_box × box_from_tool`。不允许两端各选一个互不一致的抓取。真实关节绕圈保留，不通过逐关节模 2π 操作伪造连续路径。

### 3.3 实现边界

后续实施在独立 worktree `/tmp/elfin-planning-cpp-mvp`，从本计划提交建立 `feat/planning-cpp-joint-mvp-20261211`；本轮不创建、不启动实现任务。新增 `luggage_decision_core` 包，C++17 算法库用值类型和显式接口；ROS/MoveIt 适配放在该包独立 adapter/CLI 文件。Python 只承担冻结夹具、试验编排和报表，不进入候选热循环。

| 模块 | 所有权与计算 |
|---|---|
| `SceneOwner` | 一次接收、一次校验与解码；静态机器人/网格只加载一次；支持局部占用/支撑更新和有版本的 phase views |
| `PlacementRegions` | 基于真实支撑和可用体积产生 WDH/DWH 区域与有向姿态；精确 hull/overlap/support 准入 |
| `GraspPoseBinder` | 把箱位、接触偏置、工具朝向、取放端构型绑定；保留多个合法偏置和真实有向姿态 |
| `LookaheadSelector` | 在五箱缓冲区内选择当前动作，进行有限深度/宽度前瞻；未来机器人可行性是估计，不能作认证 |
| `MotionAdapter` | 小倾角动作结构、多构型 IK、原生连接；优先连续、短路线，困难分支保留预算内 fallback |
| `DeadlineOwner` | 一个端到端绝对 deadline，认证时间在内；唯一 incumbent、唯一预算/内存记账 |
| `CertificationAdapter` | 调用固定 P0-A 原生完整认证；与姿态检查绑定同一条最终轨迹；禁止后处理后沿用旧证书 |

旧 `luggage_description`/`luggage_planning` 安装不得被新包覆盖；原生最终认证继续 pin P0A_base 文件。可复用其几何和规划接口，不把整个旧 Python 搜索包装后称为 C++ 内核。新 SceneOwner 的变更检测覆盖世界对象、ACM/default entries、附件、TF、模型和观测版本；缓存失效行为必须测试。

## 4. 搜索与运动设计

1. **区域到组合。** 每个合法支撑层生成箱位区域；在区域内生成代表位置和合法吸盘偏置。先做廉价必要条件，再做固定抓取关系下的取放端 IK/局部碰撞。近似 reachability 仅排序；只有作用域清楚的确定性冲突可以硬拒绝。
2. **有限前瞻。** 初始算法配置：buffer=5、lookahead depth=3、beam width=8。评分先比较该前瞻内可容纳的实际箱体体积，再比较残余空间可用性/支撑/入口保留，最后比较运动代价。可容纳体积并列时只采用同一套冻结的几何启发式；不把此估计称为最终装载率。完整评分公式、平局规则和候选容量由 WP-M1 落为 `search_config.json`，必须在非计分演练前冻结并纳入实现身份；计分后不得调权重或扩大覆盖。
3. **渐进求解。** 尽早获得完整认证 incumbent，再在剩余预算改善。向前看的假想动作不逐一做全链认证；即将执行的第一步必须做。按布局改进可能性和运动成本决定下一次昂贵调用，不能在相同布局上无限重抽 IK。
4. **运动结构。** 抓取—抬升—穿口—接近—释放—撤回；中间 waypoint 可优化，不能固定一条对所有场景都不成立的直线。载箱全过程约束 10°，空载动作不套用箱体倾角。保持多种机械臂构型，必要分支转换优先在空间足够处尝试，不硬拒 J3 变号。
5. **确定性边界。** 同一模型、目标、原始 seed、候选序列须可复现；不得把未固定全局随机重启隐藏为确定性多分支。有限 multi-start 不宣称完备 IK。算法内部新增实现只在新包，旧 P0A_base 不变。
6. **增量所有权。** 新箱放置只更新受影响的占用/支撑与空间查询缓存，机器人模型和静态网格不反复构建；完整最终认证不省略。所有复用均须有输入身份和替换/篡改拒绝控制。

5 s 是主要性能目标，10 s 是硬失败线。任何退化路线必须共享剩余 deadline，不能退回 1200 s 搜索后再报告“核心 10 s”。不得启动以后不计时的每箱后台优化来隐藏工作。

## 5. 冻结输入与对照矩阵

输入清单：`PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json`，绑定 55 个源文件的 SHA/尺寸。完整大文件通过已绑定的旧 manifest/保护账本追溯；任何输入缺失或身份不符先停，不重新随机生成。

### 5.1 五个单场景

| 单元 | seed | B0 来源 | MVP 运行 |
|---|---:|---|---|
| inputs03 | 0 | 已冻结 Gen-2 inputs03_seed0 | 一次 |
| inputs03 | 1 | 已冻结 Gen-2 inputs03_seed1 | 一次 |
| inputs03 | 2 | 已冻结 Gen-2 inputs03_seed2 | 一次 |
| A2 | 0 | 已冻结 Gen-2 A2_seed0 | 一次 |
| B2 | 0 | 已冻结 Gen-2 B2_seed0 | 一次 |

按上表顺序，使用原请求/派生场景、原始关节起点、箱体和模型。B0 不重跑；这是同输入与冻结档案的影子比较，不冒充同时交替 A/B。三种子是三个已定义单元，不再增加重复。

### 5.2 两套十箱序列

- A：`planning_offline_ten_boxes/20261211/workload.json` 的十个尺寸及顺序，seed=20261211。
- B：`planning_offline_four_tier_ten_boxes/20261211/workload.json` 的 22/24/26/28 寸十个既定尺寸及顺序；不把本序列改成新的 20–32 寸抽样。
- 各做 native seed 0/1/2，一共 **6 对独立累计装箱序列**，每侧每序列最多 10 个放置决策。每个序列从各自冻结初态重新开始，不沿用前一 seed 布局。
- 现有历史 A=8、B=6 的完成结果使用旧 B0 自碰撞豁免，**不是新的安全 P0A_base 序列对照**。因此实施期 WP-M3 必须为这六个序列建立新的闭合 P0A_base 对照；这属于新十箱基线任务，不是 G2-R 五例重跑，本轮不执行。
- 每种序列内部交替：seed0 B0→MVP，seed1 MVP→B0，seed2 B0→MVP。完整一侧序列结束后再运行另一侧，ROS 图和 CPU 不重叠。序列顺序 A 再 B。

### 5.3 缓冲区、公平性与离线限制

初始可见前五箱。每成功放置一箱，按冻结 arrival 顺序补入下一箱；最后不足五箱则全部可见。不能查看尚未入缓冲区的尺寸，评价器保留完整序列仅用于补充/评分。

B0 adapter 每次选择可见箱中最早到达者，按原 1200s/32slots/64native/32branches/2GiB、priority/demand/tie-prune=False 运行；MVP 可在相同缓冲区选五箱之一。该比较测量**选箱＋联合规划的整体效果**，不声称是单因素语言速度对比。

旧夹具只提供固定取箱工位，未观测到真实五箱同时摆放位置。本轮采用明确的 **虚拟五箱缓冲＋选中箱呈现在原取箱工位** 模型：未选箱在机器人工作区外，不制造五个重叠碰撞体；选中箱用相同夹具规则构造尺寸/顶面和唯一 pickup 对象。上料机械时间不属于本次规划指标且 `not_evaluated`。双方采用完全相同的呈现规则；真实五位置抓取仍需后续观测输入验证，不能据此宣称完成。

每次只有认证通过后才更新自己的累计箱体状态和原始关节起点（上一条认证 retreat 终点）。双方布局允许因选择不同而分化，不能把 MVP 的场景喂给 B0。旧箱不移动，失败不更新场景，不跳过箱子、不补造成功；一个决策在所有可见箱中仍找不到认证方案时，该侧序列终止并记录余箱。

这是**理想离线累计规划**：状态合成与 planned pose 更新只在标记清楚的 fixture 内，不进入生产观测或 cargo 提交接口。不得把它升级为实机十箱放置或真实感知闭环通过。

## 6. 门禁、指标与精确通过条件

### G0-M：独立构建、身份与演练

- 在新 worktree 只使用 `build-cpp-joint-mvp`、`install-cpp-joint-mvp`、`log-cpp-joint-mvp`；运行 source 顺序为 `/opt/ros/humble` → 只读 `install-p0a-closed` → 新包 overlay，禁止主仓 install。
- `/usr/bin/python3` 仅用于工具，CPU 10/11、domain 224、无 Atlas/Gazebo/实机。新包最多使用两个工作线程；native/独立审计顺序受同一 CPU 约束，不用后台占其他 CPU 隐藏计算。
- ament 前缀：旧 description/planning 必须指向 P0A_base，新包指向新 overlay；模型/SRDF/网格、7 边界 ACM 策略及 touch links 不变。所有相关进程 ready/end 路径无主仓 src/install。
- 源码 clean commit、完整构建/安装/参数/输入 SHA 冻结。P0A_base 及历史证据前后 0 变化，0 残留本任务进程。以后如新增高度消费者，须在相应架构文档登记 frame/height 语义。
- 演练不计分：输入身份、启动、发现、捕获、关机各跑正负控制；演练可在最多 10 min 内修复接线，保留每次失败。不消耗计分单元，不改裁判阈值。

### G1-M：行为级安装态控制

每项均通过真实已安装 API/CLI，全部通过；禁止只搜索源文件字符串。正负控制明确输入、返回码、拒绝原因和候选/场景状态：

| 控制 | 必须观察到的行为 |
|---|---|
| M1 输入与坐标 | container/world 变换、WDH/DWH 与四有向 yaw 正确；非法翻面/尺寸/身份拒绝；接触 offset 与完整 TCP 变换一致 |
| M2 联合抓取 | 构造中心抓取失败、合法偏置成功的夹具；必须找到成功偏置，并验证取放两端同一 binding |
| M3 支撑与覆盖 | 底层、上层、上层 rebind 落底、窄缝换抓取均覆盖；支持未知/遮挡/越界拒绝；已有箱不可移动 |
| M4 倾角 | 9.9°/10.0°通过，10.1°拒绝；端点合格但中间越界拒绝；计算的是箱体而非 TCP，覆盖非零工具-箱体旋转 |
| M5 IK/路径 | 同输入/seed 候选顺序可复现；真实关节绕圈不被归一化改写；IK timeout 不永久删整个区域；保留替代构型 |
| M6 场景复用 | 世界对象、ACM 显式/default、附件、TF 任一改变使相关缓存失效；无可变别名；复用与完整重建的几何判定一致 |
| M7 时限与清理 | 受控时钟＋真实超时服务：总 deadline 触发时所有未完成工作停止/拒收迟到结果；无认证不返回 PLAN_READY；资源记账归零 |
| M8 缓冲与前瞻 | 只见前五箱；补箱次序正确；选择不同可见箱的夹具可通过；未到达箱的信息不可访问；假想状态不能污染实际场景 |
| M9 安全与证书 | P0-A C1–C5 等效边界控制全过，旧/默认 ACM 拒绝，历史 14 条精确 9拒/5通；改任一轨迹或 scene 后旧证书失效 |
| M10 裁判敏感性 | 缺样本/丢 raw CDR/错误 SHA、10.01s、10.1°、自碰撞、假成功、重复计箱、修改既有箱等各独立负例被正确 BLOCKED |

M4 的连续载箱姿态采用区间上界或保守自适应细分校验，不仅查 waypoint。对串联转动关节，单插值区间内姿态角变化可用各关节绝对角变化之和作保守上界；递归细分至可证 ≤10°，不能证实则拒绝/未知，不放宽阈值。该检查绑定原始关节插值与 tool-box 变换，并用独立审计器交叉检查。自碰撞仍按原生完整 ≤10 ms 采样协议，不把有限采样称为连续碰撞证明。

### G2-M：五单场景与六对序列影子门禁

| 指标 | 定义/样本/通过线 |
|---|---|
| 成功与捕获 | 五单场景 **5/5 PLAN_READY**；每个被计数的序列放置都必须有完整六段原生认证与 raw request+response SHA，捕获覆盖 100% |
| 硬时限 | 每个 MVP 决策从完整原始输入可读时 `t0` 到返回序列化结果 `t_return`，`t_return−t0 ≤10.000000 s`，任何一次超限 BLOCKED；无方案按失败记，不以快速失败刷延迟 |
| 5 s 目标 | 对全部 MVP 成功决策报告中位数、P95、≤5 s 占比；中位数 ≤5 s 标 `preferred_target_met`，未达但所有 ≤10 s 可通过硬门并必须披露 |
| 时间口径 | 计入场景解码/增量更新、生成、IK、连接、时间参数化、10°检查、完整原生认证及响应构建；离线独立审计/报表不计入，但单独报告。只允许进程启动时加载与请求无关的机器人静态资源；每次首请求与后续请求分别列出，不能预解该请求再启动计时 |
| 时间闭合 | 互斥墙钟阶段之和与端到端差 ≤1e-6 s；并行子任务另列 CPU/跨度，不能重复相加；剩余时间必须显式归入 measured residual |
| 倾角 | 每个成功决策完整载箱区间可证最大倾角 ≤10°；每段最大值、证明/采样边界和原始 q 保留；任一不满足 BLOCKED |
| 自碰撞 | 所有原生非豁免碰撞检查通过；独立 24 对工具↔base/link1..5 审计无策略违规，且该 24 对 raw signed minimum ≥0 m；固定装配体合法豁免不改。报告最小距离，不把原生 1 mm 策略改名为数学全局零穿透 |
| 环境/支撑 | 原 hull/volume/contact/attached-body 准入不放宽；沿用被冻结的 support 判定和阈值，逐箱报告 ratio/质心/间隙；A2/B2 必须 ratio=1.000（数值绝对误差 ≤1e-12）、质心在支撑凸包、0 箱体穿透 |
| 完成率非退步 | 每个 A/B×seed 配对分别比较 `N_MVP ≥ N_B0`，N=认证放置且不重复的箱子数，完成率=N/10；六对全部满足。不允许仅合并总数遮掩单序列退步 |
| 装载率非退步 | 每对 `Σ实际箱体体积_MVP ≥ Σ实际箱体体积_B0 −1e-9 m³`；利用率分母为同一冻结内腔 hull 体积，含 chamfer，不用包围盒代替；六对全部满足 |
| 最小样本 | 五单场景缺任何一例即 BLOCKED；序列两侧任一基础设施失败则该对 not_evaluated、整体不能 PASS。每对两侧至少有一个认证放置，避免 0 对 0 伪通过；缺有效样本不能豁免 |
| 十箱全完成 | 另外报告六个序列中 N=10 的比例。非退步不自动等于 10/10；只有六个序列均 N=10 才能称本矩阵“十箱全完成” |
| 内存/证据 | 保留 2 GiB 搜索资源记账 cap，运行前 ≥20 GiB 可用证据空间。同步峰值 RSS 与原始响应体积逐单元报告；响应 trace 上限 40 MiB，溢出使该单元证据门 BLOCKED，不丢 replay 必需数据 |

旧单场景的 8 维布局分保留为诊断，不把旧“深度/角落”排序重新立为新全局目标。序列体积/完成率是主评价。名义轨迹时长、carry 关节总路程和绕行比全部对照披露，不预设短路径必然成立。

上表是冻结矩阵的 AND 回归门：每个必需单元的硬要求必须 100% 满足；它检测有限矩阵内任一退步，不估计真实行李总体可靠性。最多 65 个 MVP 决策（5 单例＋6×10）、60 个新增 B0 序列决策。不得把随机种子重复成功解释为完备可达性证明。

计分期间失败不重跑、不调参数。安全/身份/资源失败立即停整个矩阵；普通无方案终止该侧序列并保留 N 和余箱，可继续下一独立配对；硬时限或质量门失败按 BLOCKED 收口，不用额外重复覆盖失败。

## 7. 实施顺序与工具入口契约

以下 CLI 是 **WP-M0 要实现的接口契约，目前不存在，不能假称已运行**。

1. **WP-M0：冻结输入适配与裁判。** 实现 `scripts/production/cpp_joint_shadow.py`，读取本计划 JSON；迁移历史 ACM 只派生新离线副本/identity，不改原文件。实现健康/负例 CLI 控制、虚拟 buffer、双独立累计场景、证据与指标采集。先通过 M1/M8/M10；不能花费计分机会调接线。
2. **WP-M1：C++ 联合选择与场景库。** 新包实现第 3/4 节；冻结完整评分、候选覆盖、配置和确定性。通过 M2/M3/M5/M6，并与源冻结实现做同输入几何/支持对照。保留近墙、上层落底、需要换偏置等对抗夹具。
3. **WP-M2：运动与限时认证。** 在同一新包加入 constrained motion adapter 和 10°检查；通过 M4/M7/M9。只用非计分复制夹具诊断，不修改 P0A_base。
4. **WP-M3：演练后干净提交、影子计分。** G0/G1 全通过、collector 和 judge 冻结后按第 5 节跑 G2-M。单场景只跑新模块；六对序列建立新的安全 B0 对照并交替运行。任一必需门不满足则 BLOCKED，不能接生产主链。
5. **WP-M4：接入准备。** 仅在全部硬门 PASS 后提出 opt-in 接入差异，保持单一 Prepare/Execute 入口及默认旧链。真实五位置观测、执行/放后实测提交属于独立集成验收；影子通过不自动授权实机。

建议实现构建命令（在新 worktree，旧包不重建）：

```bash
source /opt/ros/humble/setup.bash
source /tmp/elfin-planning-demand-v2/install-p0a-closed/setup.bash
colcon --log-base log-cpp-joint-mvp build --build-base build-cpp-joint-mvp \
  --install-base install-cpp-joint-mvp --packages-select luggage_decision_core \
  --executor sequential --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
```

影子工具固定命令语义：

```text
/usr/bin/python3 scripts/production/cpp_joint_shadow.py --matrix <frozen-input-json> \
  --phase controls|readiness|score|audit --evidence <new-output> \
  --baseline-prefix /tmp/elfin-planning-demand-v2/install-p0a-closed \
  --candidate-prefix <new-worktree>/install-cpp-joint-mvp --domain 224 --cpus 10 11
```

`score` 必须自己执行固定矩阵/交替顺序、拒绝 dirty/hash 漂移、拒绝已有输出目录、阻止重跑已计分 ID；不提供隐式 seed 跳过或预算覆盖。需要改变 workload/门槛/评分规则时另立 generation，不能改已执行计划。

## 8. Dump Matrix 与交付

未来实施证据写主仓 `docs/status/evidence/planning_cpp_joint_decision_mvp/<run-date>/<attempt>/`，每个 attempt 独立且不覆盖。本轮仅交付此计划和输入哈希清单。

| 边界 | 必须保留 |
|---|---|
| 运行身份 | clean commit、安装文件 SHA、运行环境/CPU/domain、源输入 SHA、所有过程起止路径、工具版本、closure 前后对比 |
| 请求/缓冲 | 原始冻结输入、可见五箱列表、arrival/refill、实际起点 q、原始场景/ACM/附件、支持/volume/接触域、推导来源 |
| 候选与决策 | 被选/被拒组合、拒绝类别、候选容量/未探索计数、前瞻得分及为何选该箱；不能只有“无解” |
| 运动与安全 | 原始 IK/连接请求响应、完整六段轨迹与实际认证 raw CDR、姿态检查、独立 FCL 最小距离/碰撞对、支持/重叠复核 |
| 序列状态 | 每次认证前后各自的累计 scene、box IDs/pose、原始关节父链、不可重排检查、失败时全部余箱 |
| 时间和资源 | t0/return/first-certified、互斥阶段、原生调用数、RSS、搜索记账、trace字节；超时/中止路径也保留 |
| 总结 | paired_metrics.json、verification.json、manifest.json、全部失败索引及可独立复算的报告 |

依照 evidence-storage 规范按身份只存一次、raw CDR 无损压缩；摘要/索引保持可读。不靠截断原始认证数据达到 40 MiB 响应门槛，详细 trace 可外置，但调用数/阶段时间/选中路径等在线摘要完整且纳入时限。

报告必须分别给出：基线继承、实际新跑、通过、失败、not_evaluated。全部数值从原始字节/阶段时钟计算。最终准入必须是 G0-M∧G1-M∧G2-M，而不是单独观察“核心函数很快”。
