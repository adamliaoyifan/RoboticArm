# Step 0：局部动作预计算前置核验（2026-12-10）

**结论：Step 0 未通过，Step 2 没有开始。** 旧 IKFast 资产不满足冻结的数学一致性门；按用户“暴露阻断先停下汇报”要求，未继续启动 Atlas 三种子矩阵。严格 Atlas 加载已打通，但没有合格 A1 准备基线。下面分别列出已证事实、未完成项和可计算的局部耗时上限；不将诊断探针当作完整计划验收。

## 身份与范围

- 工作树：`/tmp/elfin-planning-demand-v2`，分支 `perf/planning-demand-digests-20261210`。
- 用户计划：主工作区同名计划，逐字冻结提交 `4dcc492b7d9a8773b59a3fe4d5215d3e28b899e3`；起点 `b08a5c50`。本轮没有修改 `src/`，没有改变产品默认、排序、停止/改进窗口、EIT*、认证器或后处理。
- 诊断工具：`afbe8aaf`，JSON 类型修正 `1aeda2d5`；安装态行为控制入口 `73716b0c`。固定见证和 C++ 模型探针在工具首次提交前运行，输入、脚本与二进制另存 SHA；属于非计分诊断，未冒充干净提交上的正式准备矩阵。
- 归档：`docs/status/evidence/planning_demand_v2/20261210/`；A=`26cd9d24`、B=`0bb39929`。本轮 HEAD 与 B 的产品 `src/` 无差异。
- inputs03 manifest SHA256：`41ef98f7430e0035ce23edb7508292504aa5a3c241f0026091ea003b24f9f248`；使用归档 2.01 m 舱顶。未构建新 2.117 m 动作库；该项未评估。
- 仅 `/usr/bin/python3`，先 source 环境，禁止写字节码；主 `install/` 前后 6,600 项清单一致，SHA256 均为 `fe6de10a28776d27b46536dfba74b0b5f4f5787125ef9a52afe71f29a670b341`。清单覆盖普通文件、文件符号链接内容与目录链接本身，不递归跟随目录符号链接。
- 无 Gazebo、无控制器命令、无实际放箱。离线验证节点使用 ROS domain 224、CPU 10/11；A/B 顺序独占，两节点均已退出。无需新的资源预算。
- 本轮证据根：`docs/status/evidence/planning_step0_precompute/20261210/`（以下均相对此目录）。

## WP-0.1：证书减少与固定见证

| seed | A 入队/实际认证/有效/拒绝 | B 入队/实际认证/有效/拒绝 | 有效数量变化分解 |
|---|---|---|---|
| 0 | 31 / 30 / 28 / 2 | 32 / 27 / 25 / 2 | 少提交 3 次；拒绝数不变 → −3 |
| 1 | 31 / 30 / 28 / 2 | 32 / 31 / 27 / 4 | 多提交 1 次；多拒绝 2 次 → −1 |
| 2 | 32 / 29 / 27 / 2 | 31 / 28 / 26 / 2 | 少提交 1 次；拒绝数不变 → −1 |

六次均停在 `BRANCHES_CAP`。入队但未实际认证不等于已证不可行；实际调用与工作项入队不是同一计数。全部原生认证拒绝位于 carry，原生原因 `COLLISION`。不能把少掉的有效证书写成“经证明的等价去重”：目前这种证明的数量为 **0**。

抽取 B 所有 8 条拒绝见证、每种子最后一个有效见证（共 11 条），分别发送给 A、B 已安装的原生验证器，保持原始请求字节与冻结参数。**22 次调用，A/B/归档判定差异 0**。比较整体 result/all_valid/detail 与每腿 edge/valid/reason/detail。原始响应保存在 `fixed_witness02/`，不是重新搜索出的路线。A/B 验证器二进制 SHA 相同。

结论限于这些固定见证：没有观察到验证语义漂移。不同随机搜索路线的拒绝与提交数差异可以闭合数量账，但尚未证明所有未提交分支的反事实结果，也没有证明它们是可删除的重复绑定。`0bb39929` 可保留为研究候选，不能据此宣布原有效证书非退步门通过。**本轮没有冻结 Step 2 起跳 A1**；若后续无法闭合原方案要求的因果/可复现门，仍按计划回到 `26cd9d24`，不能悄悄调整基线。

## WP-0.2：互斥时间账与 T_ceiling

按 `batched_search` 的最内层原生阶段时间区间扫线，嵌套只记一次；记账只计原生区间之外的部分，其余列为客户端与等待。六例外层闭合误差为 0 s。这个闭合不代表局部求解器内部缺失计时已经恢复。

B 的阶段互斥墙钟（秒，包含阶段封装/RPC）：

| seed | 请求总墙钟 | PICK 局部 | PLACE 局部 | align | aperture IK | connection | connection_check | certification |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 311.099 | 5.792 | 9.469 | 2.241 | 8.382 | 132.506 | 3.401 | 67.337 |
| 1 | 311.910 | 7.358 | 11.375 | 2.908 | 7.396 | 111.034 | 2.054 | 71.930 |
| 2 | 346.075 | 7.294 | 11.474 | 2.542 | 9.887 | 140.024 | 2.969 | 78.418 |

实际连接 RPC（计数不同于阶段访问数，不相加到上表）：

| seed | 成功 | edge1 STATE_CHECK_CAP | edge3 DEADLINE | edge3 输出复验碰撞 | 实际 RPC 合计 |
|---|---:|---:|---:|---:|---:|
| 0 | 119 | 23 | 9 | 0 | 151 |
| 1 | 148 | 17 | 4 | 1 | 170 |
| 2 | 143 | 21 | 8 | 1 | 173 |

- edge1 检查额度失败的请求/响应边界时间合计为 22.141 / 16.679 / 21.665 s；edge3 截止失败为 45.100 / 20.030 / 40.111 s。这些是实际失败成本，**不是已经证明可被局部预计算消掉的成本**。
- 两条 `STATE_COLLISION` 都已进入规划并得到几何路线，随后输出稠密检查失败：不是端点 IK 不可达。seed1/2 分别检查 16,208 / 21,416 状态，最后接触 `pickup_box / placement-prior-occ-voxel-101/150`。
- 当前归档能区分原生连接 initialization、endpoint、search、output 检查，以及关节差/J3 换侧；J3 换侧本身不能证明无法同分支连接。
- 实际认证响应 A 有 2/2/2、B 有 2/4/2 条 carry 碰撞；B 没有原生 5 s 认证超时响应。阶段访问比实际响应多，不能将差额称作超时。
- 局部响应只有 `elapsed_s`、完成状态与种子/分支信息。**contact/transit/连续 IK、场景构建、碰撞检查内部时间无法从现有响应分离**，不能编造互斥细分。

**局部档（历史 B、未启用 Atlas 的粗上界）**：假定 PLACE 整段成本归零，最多省 9.469 / 11.375 / 11.474 s，中位 **11.375 s**，约当前 B 中位请求的 **3.65%**。实际仍要当前场景复验、查询和目标精化，净收益只会更小。仅此杠杆达不到 35%（当前 B 中位需要省约 109.168 s）。即使把 PICK、PLACE、开口 IK 都算作免费，中位也仅 26.129 s；其中 PICK 超出 Step 2 V1 局部放置资产范围，不能作收益承诺。

**扩展档**：`T_ceiling_s = not_evaluated`。没有证据把失败连接、候选展开逐项归为可由动作库消除的工作；A1 合格 Atlas 基线也尚未运行。因此不得把所有失败耗时或全部客户端余量并入扩展上界，不能用历史 B 的 11.375 s 冒充计划最终 A1 的 T_ceiling。`summary.json` 对最终标量写 `null` 并记录原因，保留可计算的历史局部档。

## WP-0.3：严格 Atlas 资源解析

冻结 URDF 指向原 recapture 安装下 `elfin_controllers_sim.yaml`，运行的包解析器却定位到主安装目录。严格身份门比较资源实际路径，因此发生 `ATLAS_RUNTIME_RESOURCE_PATH_MISMATCH`，即使内容相同也不能直接跳过。

隔离建立 `install-step0-resources` ament 前缀，仅让 `elfin_control` 指回原归档 share。先核对控制器 SHA256 与 qualification 中的记录相同（`afe3f69d…eaea65e6`），不改 URDF、不换 receipt、不降低路径/内容校验。**实际已安装加载器：原 resolver 拒绝，隔离 resolver 返回 QUALIFIED**。证据 `atlas_identity_probe.json`。

这只解决加载入口。A0/A1 的 seed0/1/2 全准备矩阵尚未启动；不能报告 A1 的墙钟、IK 次数、布局或证书数。`atlas_a0_a1_matrix.json` 保留全部六单元为 `not_run`，指标为 null。停止原因是 Step 0 模型资格失败后的用户门控，不是实验跑出了零耗时。

## WP-0.4：旧 IKFast 与冻结认证模型不完全等价

独立 C++ 探针链接实际 MoveIt，使用归档验证器 URDF/SRDF 计算 `elfin_base_link → suction_contact_frame`。IKFast C++ 未改，配套原版本头为 `0x10000049`，探针安装于 `install-step0-ikfast/bin/step0_ikfast_audit`。没有替代为手写近似 FK。

样本：seed0 固定随机数 1,000 个限位内 q；200 个边界控制（100 贴近关节限位、100 J5 接近零）；全部六个历史 A/B 成功认证的 PLACE_RELEASE/PLACE_RETREAT 采样点与 knots，按完全相同六关节值去重后 54,921 个。保留所有来源 seed，不按接近程度合并。随机 q 只是关节限位有效，不宣称全臂碰撞有效。

| 样本 | 数量 | FK 最大位置误差 | 超过 10 μm 数量 | IK 解经 MoveIt FK 最大位置误差 |
|---|---:|---:|---:|---:|
| 随机 | 1,000 | 12.067 μm | 51 | 17.283 μm |
| 边界 | 200 | 11.532 μm | 2 | 11.388 μm |
| 历史 PLACE | 54,921 | 8.764 μm | 0 | 8.764 μm |

所有姿态误差低于 1e-4 rad；但位置门是 AND，**旧 IKFast 资格失败**。这不是 1 mm 碰撞容差失败，也不代表已认证原生路径不安全。

链定义差异已直接核实：资产 joint2/5/6 原点使用 ±π/2，当前认证 URDF 为 ±1.5708；joint3/end 为 π 对 3.1416。差约 3.673e-6 / 7.346e-6 rad，在长连杆上传播为微米级位置差。数值原值及全部样本/结果见 `ikfast_audit.json`、`ikfast_inputs/`、`ikfast_results.tsv`。没有修改生产 URDF 来迎合旧资产。

历史样本均找到了经限位筛选的邻近分支，最大原始关节差约 1.741e-5 rad；但冻结计划没有给近奇异分支匹配的数值门。本探针只将每个解恢复到最接近原始 q 的合法绕转后检查，不枚举所有可行 ±2π 组合，所以 **100% 分支/全部绕转恢复门未完整验收**。另有 104 个随机/边界样本在该探针策略下没有被接受的解，不能扩大解读为目标绝对不可达。超限解不会作为通过解记录。

计划允许的后续替代是现有当前模型原生多种子/连续 IK 离线构建，或按精确认证 URDF 重生 IKFast。本轮不带错使用旧资产、不放宽门槛；替代构建器尚未实现/验收。

## Step 0 门表

| 项 | 状态 | 已有证据 / 缺口 |
|---|---|---|
| WP-0.1 固定见证 | 通过有限样本 | 11 × 2，差异 0 |
| WP-0.1 因果与起跳基线 | 部分完成 | 提交/拒绝差额闭合；没有等价去重证明或合格 A1 |
| WP-0.2 外层时间闭合 | 通过 | 六例 0 s 误差；不是内部子阶段闭合 |
| WP-0.2 内部细分、扩展 T_ceiling | 未评估 | 原始字段不足，局部档已给出，扩展档未证明 |
| WP-0.3 身份解析 | 通过加载探针 | 原字节、严格 loader，QUALIFIED |
| WP-0.3 三种子 A0/A1 | 未运行 | 按阻断门停止；全部六单元保留未运行 |
| WP-0.4 数学一致性 | 失败 | 53 个 FK 样本、152 个样本的返回解超位置门 |
| WP-0.4 完整绕转/分支 | 未完成 | 最近原分支探针不等于全部绕转枚举 |

## 计划 3.2 硬门逐项状态（Step 2 未开始）

| 硬门 | 门槛 | 本轮状态 |
|---|---|---|
| 完整认证选中方案 | B 3/3、固定见证差异 0 | not_evaluated（旧固定见证不能替代新 B） |
| 最终布局 | B 3/3 不劣 A | not_evaluated |
| 可达正控覆盖 | 100% | not_evaluated |
| 有效证书 | 不降或 100% 等价去重、零未解释碰撞退步 | not_evaluated |
| 自动化回归 | 聚焦+新增六类全过、扩展新增失败 0 | not_evaluated（现有控制见下，不是 Step 2 六类） |
| 局部见证消费 | ≥70%，命中 ≥10 | not_evaluated，Step 2 命中样本 0 |
| 下游冗余局部重算 | 0 | not_evaluated，未实现 |
| 在线 IK 次数 | 中位 −50% | not_evaluated |
| frontier+compact | 中位 −40% | not_evaluated |
| 失败全局连接 | 中位 −30%，基线 ≥10 | not_evaluated |
| 净准备性能 | 中位 −35% 且 ≥0.5 T_ceiling | not_evaluated，A1/T_ceiling 未冻结 |
| 资源 | 索引 ≤256 MiB，RSS ≤A1+150 MiB，请求 ≤2 GiB | not_evaluated |
| 选中名义轨迹时长 | 中位恶化 ≤15% | not_evaluated |

离线构建总时长/磁盘/覆盖空洞、分支切换、在线回退次数与耗时也全部未评估。没有将空值写成零收益或零失败。

## 验证、保留与复算入口

- 固定见证：`planning_step0_fixed_witness.py`，`fixed_witness02/result.json`；首轮显式 rclpy context 与默认 executor 不匹配的诊断入口失败保存在 `fixed_witness/`，修复为同 context executor 后才完成 22 次调用。
- 时间账：`planning_step0_breakdown.py --archive docs/status/evidence/planning_demand_v2/20261210 --output <新文件>`；`native_breakdown.json` 保留全部请求引用、失败原因、区间和输入 hash。两次工具读错 connection_check schema/NumPy bool 序列化失败日志保留，修复后的第三次完成；不属于产品规划失败。
- IK：`planning_step0_ikfast_samples.py` 冻结输入，`scripts/diagnostics/step0_ikfast/` 构建安装探针；原始构建缺 LAPACK 链接失败与修正后构建日志均保留。只写隔离前缀。
- 安装态聚焦控制：`planning_step0_installed_controls.py`，检查所有加载的 `luggage_planning` 模块都来自 `install-plan-opt`。初次两轮 pytest 插件收集缺少 helper 路径失败保留；最终用明确 helper 路径及关闭自动加载无关插件完成：**38 项通过（0.56 s），产品模块导入来源全部通过安装态校验**。
- 证据索引：`summary.json`、`manifest.json`、`native_breakdown.json`、`atlas_a0_a1_matrix.json`、`ikfast_audit.json`、`install_integrity.json`。原归档不覆盖、不删除；证据留本地。

**下一步需要补齐的不是 Step 2 产品代码，而是合格 A1 基线、局部内部计时及扩展上限的因果边界，并按计划选择当前模型的离线 IK 构建器。未满足这些条件前不宣布 Step 0 完成。**
