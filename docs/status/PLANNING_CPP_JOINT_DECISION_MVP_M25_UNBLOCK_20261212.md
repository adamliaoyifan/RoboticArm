# C++ 联合决策 MVP：WP-M2.5 定向修复与阻塞报告

- date: 2026-12-12
- branch: feat/planning-cpp-joint-mvp-20261211
- base_revision: 58b7c736
- tested_source_revision: 78ae2d5c8b4d4dd39c34b4159ab2e1bb17a81f5b
- status: BLOCKED
- scope: 非计分 WP-M2.5；未启动 WP-M3，未接生产主链

## 1. 结论与适用边界

本轮目标是在不改变安全及时间门禁的前提下，修复五个已测得的耗时瓶颈，使三个真实场景能在 10 s 内返回认证的六段计划。五项实现已提交，G0-M、G1-M 通过；**WP-M2.5 总体 BLOCKED**。真实 `inputs03_seed0` 的端点预筛可以成功，但载箱 carry 的局部连接遇到场景碰撞/IK 失败，未产出完整六段轨迹，原生认证调用数为 0。

依用户停止规则，`A2_seed0`、`B2_seed0` 均为 `not_evaluated_after_stop`，没有继续真实场景矩阵，也没有重跑首个真实场景争取通过。只对已失败首候选补做一次独立于矩阵的离线取证重放：固定原绑定，保存三套 phase 场景、已完成三段及 carry 失败状态，不启动认证服务，不具有执行权限。

以下三种结果不能混为一谈：安装态有限行为控制通过；微型运动夹具通过；真实装箱仍失败。没有 10 箱完成率、装载率、三个真实场景成功率或端到端提速结论。

证据根目录 `E`：
`/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt02/`。
本目录是新证据；`attempt01`、P0A_base 和其他历史证据保持原样。入口为 [manifest.json](evidence/planning_cpp_joint_decision_mvp/20261211/attempt02/manifest.json)。

## 2. 实现、身份与约束

| 用户要求 | 本次实现 | 保留的边界 |
|---|---|---|
| 连续时间参数化 | 关节折线简化后采用连续速度 quintic Hermite；内部节点不再逐点停稳；速度/加速度用 Bernstein 包络细分校验，曲线偏离保留弦段受 1 mrad 限制 | 原始关节绕圈不归一化；0.3 rad/s、0.5 rad/s²；最终 ≤10 ms 采样；完整 ValidateRouteV2 不变 |
| 场景查询减负 | 缓存六轴标量限位，每个 SceneOwner 复用受锁保护的 scratch RobotState；先布尔碰撞检查，必要时走原有容差检查；工具↔臂杆距离用模型推导的保守 Lipschitz 下界复用 | 24 对在线裕量仍为 ≥2 mm；场景/ACM/default/附件/TF 改变使缓存失效；不能以缓存下界冒充精确距离 |
| phase 内存化 | `scene_->diff()` 修改一个载荷及其 ACM 行；搜索不再反复 PlanningScene 序列化/反序列化 | 完成六段合成的候选才物化认证用完整场景；审计/失败取证保留显式物化接口；主场景无可变别名 |
| Stage-2 预筛 | 六段生成前检查 pick approach/pick/lift、opening outside/plane/inside、place entry/release/retreat；按原始关节距离排序有限替代解 | +0.25 m retreat 优先，+0.15 m 合法回退；不硬拒 J3 换号、不抹掉 2π、不把数值失败当作整个箱位不可行 |
| 输入与认证 | 跳过不会被恢复器消费的历史整图/响应解码；C++ 直调固定 P0-A validator；在 FastRTPS 实际序列化和接收反序列化边界捕获原始 CDR | Python 仅保存/校验原始字节并 Zstd 压缩，无 draft 二次编解码；不支持的 RMW 拒绝；认证前工作线程停止；哈希仍绑定实际字节 |

连续载箱倾角证明已覆盖**实际 quintic 曲线**，用 Bernstein 导数上界和递归细分约束角变化；独立 Python 审计同一插值协议。≤10 ms 的原生碰撞采样仍是离散协议，未将其描述为连续碰撞证明。

实现提交：`8b7f59d7`（五项修复）、`6966b1e9`（退出取证竞争修复）、`78ae2d5c`（空证书失败捕获和逐次失败取证）。真实场景在干净 `6966b1e9` 上运行；最终全套安装态控制及离线首候选取证在干净 `78ae2d5c` 上运行。后一个提交没有继续搜索或更改候选策略。

最终身份见 `E/implementation_freeze03.json`：

- 冻结计划 SHA-256：`6a3e8dd17f96828b685b2eed45f8247556847c279f1f299b3f270ca71a59f003`。
- 输入矩阵 SHA-256：`67a4aebfd52c91c3edd66d6d68e6b89d3c13ab736069e1576a13ac70b06ffd7a`。
- 新配置 SHA-256：`841785bc6b5b30c362ca4f9a379aa3379a26aaa3a037db0003515bc8286055c3`；仅按本轮授权更新认证预留时间，冻结门禁未修改。
- pinned `validate_route_node` SHA-256：`25c8f8b90f0bc9e9798e2ac98241cbe2d3a8506875a2d1c6a67a6b37142f6484`。
- `/usr/bin/python3`，CPU 10/11，domain 224；运行环境依次为 `/opt/ros/humble`、只读 `install-p0a-closed`、新 `install-cpp-joint-mvp`。未 source 主仓 install。
- `luggage_description`、`luggage_planning` 均解析到 P0A_base；新 core 解析到本 worktree 的安装。Atlas OFF；本任务未启动 Gazebo/实机。

2 GiB 记账、40 MiB 响应上限、10°、10 s、5 箱可见窗口及冻结输入均保持。已有 full-support 候选谓词与旧链 0.6 阈值的覆盖差异仍是未闭合项，本轮未擅自改选点政策；不得据有限控制声称布局覆盖或装载率已经等价。

## 3. 门禁结果

| 项目 | 结果 | 本轮证据与限制 |
|---|---|---|
| G0-M | PASS | 干净源码/安装身份，19 个安装 Python 文件一致；保护目录零变化；127 份实际 ready/end 进程快照无主仓路径污染；任务进程全部退出 |
| G1-M 安装态全套 | PASS | `final_controls03.xml`：123/123；CTest 2/2；另执行安装态连续时间控制及归档失败曲线回归 |
| M1 | PASS | 坐标、四有向 yaw、非法输入及五份冻结场景恢复 |
| M2 | PASS | 中心抓取失败、同一合法偏置在取放两端成功 |
| M3 | PASS | 底层/上层/rebind/窄缝/未知/遮挡/已放箱不可变 |
| M4 | PASS | 10° 边界、端点合格但曲线内部越界、非零 tool-box 旋转、实际插值独立审计 |
| M5 | PASS | 确定候选顺序、原始绕圈、有限 IK 失败不污染后续请求 |
| M6 | PASS | 完整失效矩阵、内存 phase 与全量重建一致、无别名、scratch 并发、精确 FCL 与距离下界控制 |
| M7 | PASS | deadline、迟到/挂起服务拒收、线程停止、记账归零；新增退出竞争、空/缺失/畸形证书失败捕获 |
| M8 | PASS | 五箱可见、补箱次序、非 FIFO 选择、不可见未来隔离、假想状态隔离 |
| M9 | PASS | 重新运行 pinned P0-A C1–C5：七边界、显式/default ACM；历史 14 条精确 9 拒/5 通；实际 RMW 原始字节对端一致 |
| M10 | PASS | 独立裁判对缺 CDR、SHA、倾角、deadline、自碰撞、假成功、重复箱和改既有箱等负例拒绝 |
| 微型 readiness | PASS | 完整六段、原生认证和独立审计；0.642 s；不是三个真实装箱场景 |
| inputs03_seed0 | BLOCKED | 20 次有限尝试，0 完整计划，0 原生认证调用 |
| A2_seed0 / B2_seed0 | not_evaluated | 按真实几何/IK 阻塞停止规则未启动 |
| 三真实场景 ≤10 s / ≤10° / 独立 24 对审计 | 未达标 / not_evaluated | 无成功完整轨迹；不能用核心返回时间代替认证 PLAN_READY 时间 |
| WP-M3 / 主链接入 | not_evaluated | 未启动计分，未授权生产接入 |

距离快路径控制包含 2 mm 边界两侧、负距离碰撞见证、局部查询确实命中下界、世界/ACM/附件/TF 更改后必须重新精确查询；既验证判定一致，也验证下界不高于精确 FCL 距离。有限夹具通过不等于所有配置的统计成功率证明。

## 4. 真实场景为何停止

`E/real_diagnostic_summary.json` 汇总原始 `inputs03_seed0_diag01/decision/core_result.json`：

| 失败原因 | 尝试数 |
|---|---:|
| carry 局部 IK：SCENE_COLLISION | 8 |
| carry 局部 IK：ITERATION_LIMIT | 1 |
| 端点预筛失败（仅该次尝试） | 10 |
| align 达到搜索截止时间 | 1 |

端点失败中，6 次为工具↔臂杆在线裕量不足，2 次场景碰撞，2 次迭代上限。首候选九个端点均通过；它完成 align、pick contact、pick lift 后，在通往 opening outside 的 carry 插值中失败。端点可行不能推出二者之间指定的局部任务空间路径可行。

首候选箱中心为 container 绝对坐标 `[-0.4771982193, -0.7777410928, 0.6535676676] m`、yaw=0；抓取相对中心的接触偏置为 `[-0.0003821221, 0.0018617636, 0.1236644335] m`。这些是**未认证尝试**，不是可执行放置结果。

`offline_failure_replay01` 精确固定同一首绑定，仅重放这一次：

- carry 第一目标（waypoint index 0），插值 segment 67/91 失败。
- 失败目标 world 坐标 `[-0.2047092864, 1.1339975236, 1.1038293476] m`；完整姿态、上一 q、失败 q 均在 `result.json`。
- 对该失败 q 的精确 FCL 查询仍为 `SCENE_COLLISION`；24 对工具↔臂杆 raw signed minimum 为 **+0.044969338 m**。该值来自诊断 SceneOwner 的精确查询，不冒充完整轨迹的独立审计；它表明这一失败状态的拒绝不是 24 对的 2 mm 裕量不足。
- 三套完整 phase 场景和三段部分轨迹已保存，原始 CDR 的 SHA 与 Zstd 副本见 `replay_bundle/manifest.json`。重放耗时 0.847 s 仅是单次取证耗时。

**已观测：** 给定 guide 和局部 IK 连接出现碰撞拒绝。**源码机制：** 端点预筛不验证中间路径，约束引导连接仍可能进入碰撞状态。**未证：** 具体非 24 对碰撞物体、是否存在另一条 ≤10° 连续路径、换 guide/分支能否在剩余时间内成功。未把一次有限搜索失败推成箱位或整个任务几何不可行，也未放宽倾角或时间门槛。

原始真实运行还暴露出 Python 在处理 `certificate:null` 时的 AttributeError。输入、接触收据、完整 core_result 已先落盘，但没有完成正式结果发布。因此完整 `t_return-t0`、端到端闭合为 **not_evaluated**。随后修复失败处理并通过新增安装态控制；原运行没有被覆盖或重跑。原始证据缺口与补充离线取证分别标注。

## 5. 耗时与内存：只报告测到的范围

真实 inputs03 互斥分解如下；来自 `input_timing.json` 与 core 原始时钟，单位 s。

| 范围 | 阶段 | 耗时 |
|---|---|---:|
| 输入 | 冻结输入恢复 | 0.327768 |
| 输入 | 几何构造 | 0.041711 |
| 输入 | 接触提案及质量 | 0.043115 |
| 输入 | 文件持久化及请求构造 | 0.024896 |
| 输入小计 | input_s | **0.437491** |
| C++ dispatch | 端点 IK（扣除在线检查） | 0.004647 |
| C++ dispatch | 合成（扣除在线检查） | 0.010214 |
| C++ dispatch | 在线安全检查 | **4.845181** |
| C++ dispatch | 原生认证 RPC / 原始 CDR 捕获 | 0 / 0 |
| C++ dispatch | 实测其余开销 | 0.340643 |
| C++ 小计 | core_dispatch_s | **5.200685** |

C++ 互斥时间闭合误差为 0 s（≤1e-6 s）。在线检查占 dispatch 的 93.2%；未对该时间进一步作 FCL 内部函数归因。core 从 t0 观测到 5.645753 s，因父进程失败处理异常，**这个值不是成功准备时间，也不是完整发布的 t_return**。认证已预留但从未发生，不能把 5.65 s 写成达成 10 s 门禁。

`/usr/bin/time` 峰值 RSS 为 166768 KiB（162.86 MiB）；搜索预留峰值 120000000 bytes，返回时会话记账为 0。这个内存样本来自失败运行，不代表完整成功认证及响应峰值。

### 5.1 输入边界的单次探针

| 无插桩 input-only 冷探针 | input_s | restore_s |
|---|---:|---:|
| `input_profile01`，优化前 | 1.421247 | 1.330176 |
| `input_profile03`，优化后 | 0.523458 | 0.439236 |

两边各 N=1，均为同一输入局部恢复实验，不是端到端 A/B。接触提案 32、质量评估 32、接受 4 均未变。另一次 `input_profile02` cProfile 只用于定位：147 次解码、144260 次 Point 构造来自重复恢复历史大场景等开销；不拿插桩墙钟外推提速。

恢复一致性检查发现 ROS2 CDR padding 差异：两份 surface 均 306260 bytes，6951 个不同字节全部位于 28887 个对齐填充字节范围，typed fields、记录、确认和 identity 无差异。保留两份原始 CDR，测试比较完整字段与语义身份；未改变产品输入或认证原始字节哈希规则。

### 5.2 原生认证余量重测

连续重定时后的归档完整轨迹，稀疏/密集各 10 次，包含各自冷启动首调用；20/20 原生验证有效，认证时活跃搜索工作线程均为 0。

| 场景 | N | RPC nearest-rank P95 | 最大值 |
|---|---:|---:|---:|
| sparse | 10 | 1.503053 s | 1.503053 s |
| dense | 10 | 3.588301 s | 3.588301 s |

配置采用 `max(P95)*1.2 = 4.305960771 s`，另留 0.05 s 响应余量，总计 4.355960771 s，从原有 10 s 内扣除。数值由单一配置生成 C++ 常量并在 ready 中供 Python 核对。P95 是有限样本估计，不是最坏时限保证；dense 是带五个已放箱的历史 B6，并非十箱最终密集场景。这批校准只证明归档轨迹在连续重定时后能通过原生验证，**不证明这些历史轨迹符合 10° 或新决策能成功**。

首次 `calibration01` 确实失败：新平滑曲线在 carry sample 4689/6076 碰到 `elfin_link3/pickup_box`。三套场景和端点与归档一致，曲线偏离旧折线在失败处 0.1816 rad、最大 0.319 rad。限制 Hermite 控制点偏离保留弦段后，`calibration02` 全部通过；没有丢弃第一次失败。

### 5.3 微型夹具与真实场景分开

`readiness01` 是 2 cm 微型运动夹具：总时间 0.642397 s，连续倾角上界 1.289971°，独立 24 对 raw 最小距离 +0.064342326 m；六段样本数 `[21,29,35,24,25,29]`。其在线 +0.015000994 m 是保守下界，未冒充精确距离。这个夹具仍用兼容 Python 驱动认证；C++ 实际 RMW 捕获的证明另由 direct-certification 控制及 `calibration02` 提供。不得用小夹具冒充真实装箱或直接链全程性能验收。

## 6. 失败留存、复核与交付

`E/task_command_ledger.json` 保存 40 次构建/运行命令、环境入口、退出码和日志；其中 8 次非零退出均在 `failed_attempts.json` 索引：旧安装复现、测试构建缺依赖、phase 几何比较两次、初次平滑认证、CDR padding 比较、退出取证竞争、真实 carry/空证书异常。修复后的通过样本没有替换原失败。

汇总校验脚本最初错误地扫描不存在的 `process_paths/native`、`python` 子目录，得到零快照。该草稿另存为 `closure_integrity_draft01.json`，经 `audit_recorded_process_paths.py` 对实际平铺及每单元 ready/end 文件重新检查：127 份快照、282 条进程记录，无污染。正式 `install_integrity_audit.json` 指向这份非空复核；原始进程证据未更动。

| 证据入口（相对 E） | 内容 |
|---|---|
| `implementation_freeze01/02/03.json` | 各提交、环境、安装哈希及 pinned 原生身份 |
| `final_suite03.json`、`final_controls03.xml`、`verification.json` | 最终 G0/G1、逐测试结果和门禁裁决 |
| `safety_controls/g1r/` | 本轮重新运行的 P0-A C1–C5 与 14 条历史见证 |
| `calibration01/`、`calibration02/` | 初次失败及修复后 20 次实际收发 CDR、时间、证书和无损压缩副本 |
| `inputs03_seed0_diag01/`、`real_diagnostic_summary.json` | 原始真实失败输入、候选、端点、core 响应、RSS、阶段时钟 |
| `offline_failure_replay01/source_input/`、`replay_bundle/` | 原输入副本、固定首候选部分轨迹/phase、精确失败状态 |
| `protected_comparison.json`、`recorded_process_path_audit.json`、`install_integrity_audit.json` | 保护树、实际进程路径、安装和零残留检查 |
| `manifest.json`、`artifact_inventory.jsonl.gz` | 总裁决、SHA 索引与完整证据文件清单 |

保护树核验 789104 个条目、778765 个独立文件，变化为 0；主仓既存两份无关未跟踪 YAML 未动。保护范围包括主仓 src/install、旧 worktree src/install、P0A_base、既有两轮装箱/诊断证据及 attempt01。没有终止主机上与本任务无关的进程；“零残留”专指本任务拥有的子进程。

遵循本次采用的 Prove It Works 原则，真实首例阻塞即保留并停止；有限控制和小夹具成功不替代用户真实验收。后续需要单独处理“合法端点之间的 ≤10° 碰撞感知连接”，并重新确认真实完整链的剩余时间预算。本轮没有继续这一新优化，也没有豁免现有门禁。
