# Planning Step 0 + Step 2 实施与验收计划：清障定界与离线局部动作预计算 V1

- **日期**：2026-12-10
- **执行对象**：Codex（隔离工作树 `/tmp/elfin-planning-demand-v2`，当前参考分支 `perf/planning-demand-digests-20261210`，HEAD `b08a5c50`）
- **参考基线与依据**：
  - 汇总进展：`/tmp/elfin-planning-demand-v2/docs/status/JOINT_PLANNING_PROGRESS_AND_RESEARCH_20261210.md`
  - 需求与阶段耗时：`/tmp/elfin-planning-demand-v2/docs/status/PLANNING_DEMAND_20261210.md`（A=`26cd9d24`，B=`0bb39929`）
  - 研究边界：`/tmp/elfin-planning-demand-v2/docs/status/REACHABILITY_FIRST_PLACEMENT_RESEARCH_20261210.md`
  - 规范契约：`AGENTS.md`（含 2026-12-10 `ceiling_z = 2.117` 裁定）、`docs/architecture/placement.md`

---

## 0. 全局硬性约束（Step 0 与 Step 2 共同遵守）

1. **隔离与零污染**：
   - 严禁修改主工作区 `install/`；所有构建与测试必须在工作树隔离前缀（`build-*` / `install-*`）内完成，运行前后记录主 `install/` 指纹一致。
   - **禁止启动 Gazebo**；本计划全部为离线准备与隔离原生节点实验，不得宣称闭环放箱成功或整箱提速。
   - 所有新开关均采用 **opt-in 实验配置**，生产默认配置不得切换。
2. **环境与解释器**：
   - 仅使用 ROS 2 Humble 系统 `/usr/bin/python3`（先 `source scripts/setup/env.sh`，确保 conda 已停用）。
   - 同一配对 A/B 必须锁定相同 CPU 配额、相同 2 GiB 实验请求记账配置、相同原生验证器参数与相同布局合同。
3. **单因子隔离（禁止混算杠杆）**：
   - Step 2 V1 **保持现有全局连接器（EIT*）、现有原生完整认证、现有停止策略与改进窗口、现有轨迹后处理不变**。
   - 布局新排序合同（Step 1：地板优先 → 5 cm 深度档 → 整层剩余空间）与本计划解耦；若 Step 2 开跑前 Step 1 已落地，则 A/B 双方必须同时使用同一版布局合同，不得 A 用旧排序、B 用新排序。
4. **ULD 高度语义契约（`AGENTS.md` 2026-12-10 裁定）**：
   - 离线局部动作构建器必须以当前活动场景的 `floor_z_container` 与 `ceiling_z_container` 为输入参数（同时支持归档 `inputs03` 的 `2.01 m` 公平回放与最新部署/现场场景的 `2.117 m` 舱顶）；**严禁硬编码 `2.01` 或 `1.48`**。
   - 尺寸字段只承载尺寸（`inner_size[2] = ceiling - floor`），坐标/边界字段必须带坐标系限定符。
5. **版本与收尾规则**：
   - 正式计分矩阵必须在干净提交（记录 base SHA、plan SHA、tested SHA）上运行；实验结束后确保全部受管原生节点已退出，失败样本按 `.cursor/rules/debug-evidence.mdc` 保留边界归档。

---

## 1. Step 0：开工前清障与提速天花板核验（Step 2 编码前置门）

> **目的**：从 `PLANNING_DEMAND_20261210.md` 已知，`seed1` 的 `311.910 s` 中 `connection` 占 `111.034 s`（175 次）、`certification` 占 `71.930 s`（32 次），合计 `182.964 s`，占 `214.056 s` 原生/RPC 并集的 **85.5%**；且 6 次实验均因 `ATLAS_RUNTIME_RESOURCE_PATH_MISMATCH` 退回在线 IK。开工写 Step 2 之前，必须先补齐以下 4 项基线事实。

### WP-0.1：`0bb39929` 有效证书数回退的因果审计
- **任务**：对 `inputs03` `seed 0/1/2`（A=`26cd9d24` vs B=`0bb39929`）的既有原始边界归档做离线审计，逐项区分有效证书减少（`28→25 / 28→27 / 27→26`）的来源：
  1. 未提交认证工作数差异（调度顺序变化导致的配额截断）；
  2. 经核实等价去重的重复绑定；
  3. 不同搜索路径导致的 carry 碰撞拒绝。
- **验收标准**：
  - 抽取 B 中碰撞拒绝的见证，在 A 与 B 相同原生验证器下做固定见证复验，确认 **固定见证判定差异 = 0**；
  - 明确给出 Step 2 的代码起跳基线建议：若确认无正确性缺陷且可复现，说明从 `0bb39929` 起跳的依据；否则从干净基线 `26cd9d24` 起跳。

### WP-0.2：`214.056 s` 原生/RPC 细粒度拆账与 Step 2 理论天花板测算
- **任务**：基于 `seed 0/1/2` 既有归档（如归档字段不足，补轻量离线日志分析或单次非计分剖析），将原生/RPC 并集拆分为互斥子账：
  1. 局部阶段：独立 `tool_ik / contact IK`、`transit IK`、局部连续 IK（`operation_local_checker.hpp`）、场景构建与碰撞检查；
  2. Atlas 配对工作（启用 Atlas 后的 `contact/transit` 精化与连接）；
  3. 全局 `connection`（`111.034 s`）：按 **成功 vs 失败**、按 **edge1 / edge2 / edge3 / transit**、按 **失败原因**（`kinematic_unreachable`、`ik_timeout`、`branch_mismatch / J3 换侧`、`local_collision`、`search_budget_exhausted`）分层统计调用次数与墙钟；
  4. `certification`（`71.930 s`）：按成功、carry 碰撞拒绝、5 s 超时分层。
- **验收标准**：
  - 阶段时间闭合误差 `<= 1%`；
  - 明确算出 Step 2 V1（保留现行全局连接器与停止策略）的 **理论最大可省时间 `T_ceiling_s`**（分别列出仅省局部阶段、以及同时省掉“无效/分支错配 `connection` + 冗余候选展开”两档上限）。

### WP-0.3：修复有效 Atlas 回放基线（消除 `ATLAS_RUNTIME_RESOURCE_PATH_MISMATCH`）
- **任务**：
  - 定位 `src/luggage_description/luggage_description/atlas_model_identity.py` 在冻结回放 URDF 控制器路径上触发 `ATLAS_RUNTIME_RESOURCE_PATH_MISMATCH` 的根因；**严禁绕过或弱化路径身份校验**，应修复回放夹具/资源解析或生成合规冻结资产，使合格 Atlas 能在相同 `inputs03` 几何（`ceiling_z = 2.01`）下合法通过身份门；
  - 在 `inputs03` `seed 0/1/2` 上跑配对对照：`A0（Atlas 回退在线 IK）` vs `A1（现有合格 Atlas 启用）`。
- **验收标准**：
  - `A1` 三种子均 **0 次** `ATLAS_REFUSED_ONLINE_IK`，且 3/3 完整认证、最终布局与 `A0` 一致；
  - 记录 `A1` 的准备墙钟、在线 IK 次数、Atlas 命中/配对连接耗时、全局连接次数、有效证书数与进程组峰值 RSS——**`A1` 将作为 Step 2 的公平基线**。

### WP-0.4：现有 IKFast 资产模型一致性核验
- **任务**：核验主仓 `src/luggage_planning/data/reachability_ikfast/ikfast_transform6d.cpp` 与当前认证机器人模型（URDF / MoveIt FK / `base→tool` 变换 / 关节轴偏置与限位）的数学等价性：
  - 样本集：`1,000` 个关节限位内均匀随机有效姿态 + `200` 个边界/近奇异姿态 + 历史回放中全部已认证 `PLACE` 局部正控姿态（至少覆盖 `seed 0/1/2` 已认证方案）。
- **通过门（全部满足才可用于 Step 2 离线构建）**：
  - FK 往返位置误差 `<= 1e-5 m`，姿态误差 `<= 1e-4 rad`；
  - `100%` 恢复历史已认证正控姿态所在关节分支（保留合法 `±2π` 绕转解，不得把不同分支合并成单一解）；
  - `0` 个超关节限位的伪解；
  - 若任一项不通过：记录精确偏差来源（链定义/偏置/工具系），改为“按当前 URDF 重生 IKFast”或“使用现有原生多解/连续 IK 作离线构建器”，不得带错使用旧文件。

### Step 0 退出产物与门控
- 报告：`docs/status/PLANNING_STEP0_PRECOMPUTE_GATE_20261210.md`
- 证据：`docs/status/evidence/planning_step0_precompute/20261210/`（含 `summary.json`、`native_breakdown.json`、`atlas_a0_a1_matrix.json`、`ikfast_audit.json`）
- **硬门**：WP-0.1 ~ WP-0.4 全部闭环并落盘后，方可进入 Step 2 编码。

---

## 2. Step 2：离线局部动作预计算 V1（架构契约与开发边界）

> **设计目标**：打通「**离线工具局部动作库 → 提前裁剪候选生成域 → 局部路径复验/精化 → 直接向全局连接与认证交付已验证局部见证**」整条链路，同时攻克三个耗时源：① 16k/29k 次无效候选推进与 `24 s` intern；② 在线局部 IK / 局部路径重算；③ 因 `entry_q` 分支错配导致的失败全局连接。

### 2.1 离线层：参数化工具局部动作库（不穷举箱型/抓法/序）

1. **索引空间与几何参数化**：
   - 在 `container_link` 绝对坐标下，仅对 **工具释放位姿** `(x_tool, y_tool, z_tool, yaw_tool)` 采样（覆盖允许的水平箱体朝向 `WDH / DWH` 对应工具偏航角及配置的局部进入/撤离动作模板）；
   - 采样边界完全从活动场景的 `floor_z_container`、`ceiling_z_container`、舱体倒角与开口几何推导（同时提供 `inputs03 / 2.01 m` 归档构建与 `2.117 m` 现行舱顶构建能力，并写入资产身份头）。
2. **多分支局部动作记录结构**（每个有效工具采样点）：
   - `branches[]`：保留多个独立关节分支（按关节分支签名区分，保留合法绕转，不合并不同 `J3`/肘腕构型）；
   - 单条分支包含：
     - 精确 `entry_q`、`release_q`、`retreat_q`；
     - 完整几何路点序列：`approach_path`（`entry → release`）与 `retreat_path`（`release → retreat`，空载）；
     - 关节限位余量、最小可操作度、单步最大关节跳变校验（沿用 `operation_local_checker.hpp` 的 `0.15 rad` 步长与 `0.01 rad` 插值碰撞语义）；
     - **`aperture_branch_signature` / 开口侧连通提示**：离线通过 Descartes 式小型分层图或连续 IK，标注每条分支与开口入口（`outside / plane / inside`）分支的连通兼容等级，优先排序与开口侧同分支（不触发 `J3` 换侧）的 `entry_q`。
3. **强制身份头与防误用门（Fail-Closed）**：
   - 资产头包含：`urdf_digest`、`scene_geometry_hash`（含 `floor_z_container`、`ceiling_z_container`、倒角）、`tool_frame`、`local_action_spec_version`、`builder_ik_id`、`grid_origin_container`、`grid_resolution_m`；
   - 运行时任一字段不匹配必须显式拒收（写入诊断码并回退在线链路），**严禁静默降级或绕过检查**。

### 2.2 在线层：三项核心机制（全部 opt-in）

1. **机制 A — 候选展开前的前置可达域筛选（前移介入点）**
   - 位置：在 `preparation.py` 展开完整绑定、`candidate intern`、`work key compute` **之前**；
   - 做法：按当前实测箱尺寸、合法抓法与当前层支撑高度，通过箱体↔工具刚体关系将离线工具动作库的可达单元格映射回箱体中心空间，与 EMS/EP 及当前允许区域求交，优先生成“**既符合当前布局合同高优档、又命中预计算多分支局部动作**”的位置；
   - **两条红线**：
     - **绝不把精确贴边/角点吸附到粗网格**：精确 EMS/EP 坐标保持原值，按查询半径 `r_lookup`（建议 `<= 1.0 × grid_step`）检索近邻工具动作分支作种子；
     - **绝不把网格空洞当不可达**：未命中的高优布局区域保留有界按需在线扩展（fallback），确保历史可达位置零漏失。

2. **机制 B — 相位隔离的局部路径复验与短程精化**
   - 对命中预计算分支的领先候选，显式按释放前后拆分两段处理（严格遵守 `placement.md` 相位契约）：
     - **带载进入→释放段（`carry` 相位：含当前箱体保守包络 + 当前实时 OCC + 释放前 ACM）**：以离线 `entry → release` 分支为种子，调用现有原生连续 IK / 短程精化重定位到精确连续目标位姿，并用**原生检查器**完整复验碰撞、FK 精度与关节限位；
     - **空载撤离段（`retreat` 相位：释放后空抓手 + 更新后 OCC + 新落位世界箱体 + 释放后 ACM）**：直接对离线 `release → retreat` 关节路径做起点短程衔接（若释放位姿偏离格点）与**原生碰撞复验**（高命中直接复用）；
   - **严禁跨相位共享碰撞缓存键**：`carry` 与 `retreat` 必须带独立相位、载荷摘要与 ACM 标识；
   - 若首选分支碰撞或精化失败，顺序尝试该格点其余预计算分支，全部失败后再回退原在线局部求解。

3. **机制 C — 局部见证直通消费（消除“筛过再算一遍”）**
   - 扩展 `src/luggage_planning/luggage_planning/atlas/proposals.py`、`joint_operation/atlas.py` 与 `preparation.py`：
     - 定义强类型 `LocalActionWitness`（绑定精确目标位姿摘要、当前 `carry/retreat` 场景摘要、已通过原生校验的 `approach_path` 与 `retreat_path`、`entry_q`、`aperture_branch_signature`）；
     - 复验通过后直接作为 `PLACE` 局部见证交付下游 `CandidateWorkflow`，**不得降级为仅传 `place_entry_seeds` 后让下游重新做 `contact/transit` IK 与局部路径搜索**；
     - 下游全局连接器（保持现行 EIT* 不变）直接消费与开口分支一致的 `entry_q` 集合，并完整保留最终原生认证。

### 2.3 必补的隔离行为测试（离线、行为级，禁止文本断言）
在提交计分矩阵前，必须新增并跑通以下安装态行为控制测试：
1. **身份门控测试**：修改 `ceiling_z_container`（`2.01` vs `2.117`）、`urdf_digest` 或 `tool_frame` 后，加载器显式拒收资产并干净回退；
2. **精确贴边不吸附测试**：偏离离线格点 `1–3 cm` 的精确角点候选，最终精化落位仍保持精确连续坐标（位置误差满足原生 FK 容差），不跳变到格点中心；
3. **相位/ACM 隔离测试**：修改释放后箱体位置或 OCC 障碍使 `retreat` 碰撞但 `carry` 合法（以及反之），验证缓存键独立失效，无跨相位误判；
4. **直通消费零重算测试**：对命中预计算且复验通过的候选，断言下游局部 `PLACE` 路径/IK 求解器调用计数为 **0**（真正复用见证，而非重新从零求解）；
5. **分支回退与空洞保底测试**：人工阻断首选分支时自动切换次选分支；人工挖空对应格点时通过按需回退仍能恢复已认证落位；
6. **2.117 m 舱顶构建控制测试**：验证离线构建器在 `ceiling_z_container = 2.117` 场景下正确产出高区工具样本且无 `2.01` 硬编码截断。

---

## 3. Step 2 决定性验收矩阵与通过门

### 3.1 实验矩阵与环境
- **工作负载**：冻结 `inputs03` 场景（同一输入、同一布局合同、同一原生验证器、同一现行全局连接器、同一配额与改进窗口、2 GiB 实验请求记账、固定 CPU 配额）。
- **对照组**：
  - `A` = Step 0 产出的 **`A1`（合格 Atlas 启用，干净起跳基线）**；同时并列报告与 `A0`（Atlas 回退在线 IK）的差值以便纵向对齐；
  - `B` = `A` + opt-in `local_action_precompute_v1`（通过独立实验 YAML 启用，生产默认关闭）。
- **重复次数与聚合规则**：`N = 3` 个固定种子（`seed 0, 1, 2`），成对运行；逐种子与中位数并报。
- **范围声明**：本矩阵编码的是单冻结场景 `3/3` 离线准备配对门（`AND` 仅说明该 3 次固定准备无退步，不代表多箱闭环成功率；闭环仿真与多箱稳定性留待后续阶段）。

### 3.2 量化验收指标与硬门

| 类别 | 指标 | 验收门槛（全部满足才通过） | 样本不足规则 |
|---|---|---|---|
| **正确性与零退步** | 完整认证选中方案 | `B` 3/3 完整原生认证；固定见证验证差异 `= 0` | — |
| **正确性与零退步** | 最终布局质量 | 在冻结布局合同下，`B` 3/3 不劣于 `A`（持平或更优） | — |
| **正确性与零退步** | 可达覆盖保底 | 正控集（`A` 中已认证的独立落位）在 `B` 检索/回退体系下 **100%** 可恢复，不允许因采样空洞丢掉已知可行落位 | — |
| **正确性与零退步** | 有效证书数 | 3/3 不低于 `A`；若减少，必须 100% 归因于经证明等价去重且 `0` 起未解释碰撞退步 | — |
| **正确性与零退步** | 自动化回归 | 全部既有聚焦控制 + 第 2.3 节 6 类新增行为测试 **100% 通过**；扩展回归新增失败 `= 0` | — |
| **机制真有效** | 局部见证直通命中率 | 在命中预计算库的候选中，`>= 70%` 直接消费已验证局部见证且 **下游冗余局部重算 = 0** | 命中样本 `< 10` 标 `not_evaluated`（不判通过） |
| **机制真有效** | 上游展开与子问题削减 | 中位在线 IK 次数下降 `>= 50%`；中位 `frontier + compact` 推进次数下降 `>= 40%`；中位失败全局连接次数（含 `edge1` 分支错配）下降 `>= 30%` | 某类基线调用 `< 10` 标 `not_evaluated` |
| **端到端性能** | 净准备墙钟（含在线查询/精化/复验） | 相对 `A1`（合格 Atlas 基线）中位数下降 **`>= 35%`**，且达到 Step 0 WP-0.2 测算理论可省上限 `T_ceiling_s` 的 **`>= 50%`** | — |
| **资源与执行约束** | 离线库常驻内存 & 进程组 RSS | 离线索引常驻 RSS `<= 256 MiB`；进程组同时峰值 RSS 相对 `A1` 增量 `<= +150 MiB`；请求记账不超 2 GiB 实验上限 | — |
| **执行侧观测** | 选中轨迹执行时长 | 单列报告，中位执行时长不得相对 `A1` 恶化 `> 15%` | — |

> **显式记录项（不设硬门但必填）**：离线构建总耗时（分 `2.01 m` 与 `2.117 m` 场景）、磁盘占用字节、索引覆盖缺口比例、分支切换次数、回退在线求解次数及回退耗时。

### 3.3 必需交付物
1. Step 0 报告与证据：
   - `docs/status/PLANNING_STEP0_PRECOMPUTE_GATE_20261210.md`
   - `docs/status/evidence/planning_step0_precompute/20261210/`
2. Step 2 报告与证据：
   - `docs/status/PLANNING_STEP2_LOCAL_ACTION_PRECOMPUTE_20261210.md`
   - `docs/status/evidence/planning_step2_local_action/20261210/`（含 `manifest.json`、离线库构建回执、3 组配对原始边界归档、阶段拆账对比、直通复用/回退计数、RSS 采样、主 `install/` 前后指纹对比）。
3. 若任一硬门未通过：停止推进并保留全部失败证据，不得切换生产默认，也不得继续叠加全局路线图（DRM/HIRO）或修改停止策略来“凑通过”。
