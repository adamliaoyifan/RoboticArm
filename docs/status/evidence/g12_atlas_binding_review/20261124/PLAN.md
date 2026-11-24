# G12 atlas 绑定复核与后续优化计划

- 日期：2026-11-24
- 状态：计划更新；身份差异已独立复核；产品修复与下一代 live 尚未执行/派发。
- 受测产品：`347f0f9b36148cf064228766fa66901204e1be78`；本次起点 HEAD：`c48233b99bad0a9d9ef145d9182f98c7e998bd43`。
- 分析输入：`docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/ANALYSIS_candidate_selection.md`；SHA-256：`9fc5cf28f77b4f4853bd78c1c21129c6fe2d04c65a5fe148a2588386d784cd31`。
- 本计划只替代旧计划中**下一次修复/验收的安排**。旧 `PLAN.md`、`REPORT.md`、manifest、receipt、release 及产品判定均不修改，不给旧代补授运行预算。

## 1. 复核结论与纠错边界

本次独立读取归档 runtime URDF/SRDF、launch 引用的 atlas 工件与 receipt，完成 `audit01.json` 的九项检查，全部通过：

| 项目 | 直接记录 / 独立复算 |
|---|---|
| `model_sha256` 含义 | `certification.EndpointModel` 对 **URDF+SRDF 原始字节**计算 SHA-256；不是箱模型身份 |
| 运行模型 | `ceb53554baadaae4be9db47a3aa96fd91439dd6968b788378b7ed26d6070c890`，与 launch 一致 |
| atlas 评审模型 | `51df00b411c9bbf57390a2a256828d195b637becd2b3ab31a5f77a49005624a5`，与 receipt 一致 |
| 差异 | 仅 Gazebo 插件 `parameters` 叶节点的控制器 YAML 绝对路径；将该路径替换后 URDF **逐字节相等**；SRDF 本来相等 |
| 两条路径的文件 | 内容相等，SHA-256 均为 `afe3f69dd0490b7f1c128b76ad58e1580af7def077f2a7c272b66689eaea65e6` |
| 场景 | receipt 与运行的 `scene_revision` 相等 |

因此，本次 atlas 被身份门拒用的差异已定位为安装前缀。此前“为当前箱型重采样 atlas”的建议撤销。这个结论只覆盖本次归档模型对，不能据此断言所有历史拒用均同因。

**仍未证明**：atlas 拒用是否造成全部 `NO_VALID_IK`；启用 atlas 是否能完成 carry；是否存在完整可行轨迹。分析件第五节修正了第一至四节的“箱模型”解释，前文的因果和优化建议必须重新按此边界评估。

本代事实仍为 coverage1 `0/1`、`BRANCH_CAP`：八次绑定准入中四拒四收，四个通过候选对应两个位置及不同抓取绑定；后续 carry 失败。不能把同一位置的不同抓取/包络当成可直接去重的相同候选。original3、混合箱序及容量未启动；P1 合格 need 为零，机制仍 `not_evaluated`。

## 2. 总目标 O 与修改顺序

**O：让 atlas 的复用资格正确跨安装前缀工作，同时保持执行认证的严格原始字节身份；在实际消费者启用、carry 机制经受控验证后，再消耗新的产品样本。**

| 小 O | Owner / 依赖 | Key results 与完成条件 | 当前状态 |
|---|---|---|---|
| O1 身份定因 | reviews/codex；无 | 九项归档检查全过；区分“拒用原因”与“IK/产品失败原因”；旧证据不变 | 本次完成 |
| O2 跨前缀复用 | eng/codex；O1 | 单一身份实现；下表 C1–C14 行为控制全过；v1 不静默升级；raw 执行认证不变 | 待实施 |
| O3 实际启用前置检查 | eng/codex；O2 | 同一安装入口行使 A1–A6；required 失败时零 Prepare/计分调用；正控确认 prepare 的 reader/router/hints 实际启用 | 待实施 |
| O4 carry 对照 | eng/codex；O2/O3 | 完整输入冻结、正负控合格；两模式同问题对照；逐分支记录 IK/连接/耗时，按实得证据决定后续搜索改动 | 待采集，不预设通过 |
| O5 新代整链验收 | reviews 派发、test/claude/glm-5.3 只读；O2–O4 | 新 build/install 回执、冻结、预演、独立 release；单箱通过再原三箱、混合序、容量 | 关闭，非 runnable handoff |

先做 O2/O3。暂不把分支预算、排序、负缓存、包络或观测策略混入同一修复；这些需要 O4 的独立证据。既有间隙、支撑、释放高度、膨胀、unknown 语义保持当前值。

## 3. O2：身份归属与接口

### 3.1 两种身份各司其职

1. 保留 `EndpointModel.model_sha256` 的现有含义，以及 issued plan、场景、执行复验、当前运行缓存的原始身份校验。**不得把全系统 model hash 改成规范化 hash。**
2. 为 atlas 资格复用新增具名、版本化的 `atlas_model_identity`。由 `luggage_description` 的小型 ROS-free 模块负责模型/资源身份；复用现有 `deploy_manifest.py` 的 package+relative-path 资源解析方式，不再引入一套通用 manifest 框架。
3. 首版只规范化明确识别的资源引用字段：本案是指定 Gazebo 插件的 controller YAML 路径。身份包含 package、相对路径、真实内容摘要；不能只比文件名或剥工作区前缀。物理依赖清单还须绑定 URDF 引用的 mesh 等真实内容，路径相同不代表文件未变。无法解析依赖、字段不在规范化规则内或 schema 未知时拒绝资格复用。其余 XML 字段保留；记录规则版本和资源清单。不要顺便忽略初始关节、插件类型、控制参数或其他“看似非运动学”字段。
4. 实际发布给 Gazebo/MoveIt 的 URDF 原文不因该身份计算而改写；不假设插件接受 `package://` 替代绝对路径。
5. launch 预检和真实 atlas loader 使用同一实现；运行诊断同时保留 raw runtime/source 身份、复用身份、规则版本及拒绝原因，名称不可混用。

### 3.2 资格链不能断开

真实入口至少有三层：`operation_launch.operation_composition` 的预判 → `load_operation_atlas` 的运行模型/场景/变换校验 → `AtlasProposalReader` 的源 qualification、NPZ/YAML 摘要、元数据依赖和工具/载荷合同。

新增 v2 receipt 须绑定**原有采样源模型、原始 NPZ/YAML、原 qualification**与新的复用身份、资源摘要及离线迁移证明。`AtlasProposalReader` 继续用源 qualification 校验源工件；不能把源 URDF 的 MD5 或 YAML 元数据伪改为当前前缀值。当前 `AtlasOperationHints` 仍绑定当前 raw 模型/场景/操作几何。

旧 v1 receipt 按原严格规则读取；不在 launch/loader 内自签、自动重写或自动降级为另一 schema。迁移是显式离线操作：校验现有源工件、模型、依赖及已有种子资格，保存报告，再由 reviews 纳入新冻结。若物理内容无变化且资格控制成立，不因箱型变化或路径搬迁而盲目重采样。

### 3.3 必测行为矩阵

使用本次归档模型和当前合法 atlas 作为固定输入，各行一次；多字段分别列出的变体各一次，禁止遇错改断言或反复跑到绿。C1–C13 经真实 loader；C14 经真实运行认证边界。完整输入、命令、返回码、具名结果、期望与实得差分都落盘。

| ID | 控制输入 | 必须观察到 |
|---|---|---|
| C1 | 原前缀、原资格、原资源 | 合法 reader 加载；有可读 atlas 内容 |
| C2 | A/B 前缀仅允许的路径变化，引用资源内容相同 | raw hash 不同、复用身份相同；合法 v2 在两前缀均加载 |
| C3 | 路径/文件名不变，控制器 YAML 内容改变 | 复用身份不同，旧 v2 被具名拒绝 |
| C4 | 被引用文件缺失 / 解析失败 | 两个变体均拒绝，不能退回“只看路径” |
| C5 | 单独改变关节限位 | 身份变化，旧资格拒绝 |
| C6 | 单独改变关节 origin / 标定变换 | 两个变体均拒绝 |
| C7 | 工具碰撞形状、mesh 内容或 scale 单独变化 | 三个变体均拒绝；依赖内容须可解析 |
| C8 | SRDF 的 group / ACM / 工具定义单独变化 | 三个变体均拒绝 |
| C9 | Gazebo 插件类型 / 初始关节单独变化 | 两个变体均拒绝 |
| C10 | NPZ / YAML 原始内容单独变化 | 两个变体均由源工件资格门拒绝 |
| C11 | 场景 / qualification 的载荷依赖单独不匹配 | 两个变体均拒绝 |
| C12 | v1 receipt 在不同 raw 模型前缀加载 | 仍按原规则拒绝；无文件写回 |
| C13 | 未知 schema / 未声明资源字段规则 | 两个变体均拒绝；不得扩大全局忽略范围 |
| C14 | 已签计划 raw 模型变化，但复用身份相等 | 执行认证仍拒绝 raw 身份不匹配；atlas 复用不授予执行权限 |

接入实现后将每个变体绑定精确用例 ID 和命令，再给评测方；本表不是声称这些尚未存在的命令已执行。验证时正常分支和负控均须可区分，不能以“所有加载都拒绝”判通过。

## 4. O3：实际消费者启用门

保持现有可选 fallback 路由兼容；新实验显式选择 `required/optional/disabled`，本次 atlas 修复验收选择 required。required 的资格/加载失败在非计分预检中结束，不能花完 Prepare 预算才从 trace 发现。optional 明示原因和真实模式，不能将它记为 atlas-enabled 样本；disabled 不加载。

预检用精确安装前缀、真实 Xacro 参数、当前场景/工具/资源，调用真实 loader；还须证明 prepare 消费者中 reader 已接入 aperture router 与 hints。launch 中“路径已配置”或顶层 hash 相等都不足够。优先复用现有诊断/状态输出，不新增 ROS IDL；不创建第二套资格判定算法。

真实入口六项控制各一次：A1 required 合法且实际激活 → ready；A2 required 缺 receipt → 拒绝且零 Prepare；A3 required 内容不符 → 拒绝且零 Prepare；A4 optional 资格被拒 → 显式 online fallback；A5 disabled → 不加载；A6 launch 预判匹配但真实 reader 未接入 → required 拒绝。保存安装身份、模式、loader 结果、实际激活状态、阶段与耗时。工程给出冻结命令前不派发新 live。

## 5. O4：把身份修复与 carry 失败分开验证

先检查本次归档是否含完整原生请求、模型/工具、场景/地图、持箱绑定、起终状态、IK 种子、限位、守卫与规划器参数。trace 的 `NO_VALID_IK` 或坐标不足以重建真实问题。缺输入逐项记 `not_evaluated`，先补原生请求采集，不用猜测目标替代。

输入齐备后冻结两臂离线对照：原 online fallback，与经过 O2/O3 合格的 atlas-enabled；使用同一组八条 carry 分支、同样原始预算/约束/当前模型，禁止放宽碰撞或新增隐形重试。每个分支/模式一次；另设同一原生求解入口的已知可解正控与限位/碰撞具名负控。若正控不成立，不得把全拒结论归因于候选几何。

运行额度：两模式及控制合计最多 1,024 次 native IK、32 次 connection，墙钟 300s、工件 256MiB；哪个先到就停，未完成单元记未评估，不追加预算、不自动补跑。准备脚本必须先 dry-run 输出精确单元/调用上限；若真实问题超过额度，回计划显式修订，不在运行时扩额。该额度是新对照的上限，不是给历史超额调用补授权。

输出逐候选/抓取绑定/分支身份、地图版本、模式、目标/种子、有效 IK 数、连接结果、IK/场景构造/连接时长及阶段终止原因。合并报表与唯一身份统计分开。atlas 有种子仍须当前 native 精确目标 refinement、全臂碰撞、守卫路径和完整认证；图集数据不能作为“当前载箱可达”的硬证明。

若 atlas 激活仍全失败，继续隔离工具姿态/种子/当前碰撞/守卫条件，不先加 branches。只有拿到同输入对照后，才裁定是否做前置包络筛查、完整身份负缓存或搜索配额公平性；相同 XY 不构成同一拒绝缓存键。

## 6. O5：新冻结与只读验收

1. 工程在隔离构建中完成受影响回归、身份 C/A 控制、build receipt、安装字节/资源依赖核对。现有规模 15 包/291 安装项仅为旧代基线；新清单增减须可解释，不能硬凑旧数字。其他 agent 的 dirty 文件、未跟踪 native-cycle 测试不混入本代。
2. O4 若有未评估项，明确对下一步的影响。至少实际 atlas 激活、正常 loader 正控和当前原生可解正控须成立；否则不把下一代名为“atlas-enabled 修复验收”。
3. 用新实现做非计分接线/启动预演，记录每次尝试。该阶段不消耗箱序；受现有仿真独占和有界墙钟约束，不借机重跑计分失败。
4. 冻结新产品提交、精确安装身份、bundle/合同/工作负载/采集额度与独立 release；另派同 lineage 更高 generation。旧 g2 release 不覆盖新字节，禁止评测方自行重写 hash。
5. Claude 只读执行单箱全周期。产品 1/1 且规定采集完整才放行 original3；3/3 后按原授权混合 seed0/1/2 与条件容量30，精确 argv 与后续放行条件在新 bundle 固定。中途失败保留样本、禁止重试计分案例，不把 SEARCH_INCOMPLETE 报成 ULD 满。
6. owner / capture / P1 机制 / product 分列；P1 至少一个合格 need 才可评价，否则 `not_evaluated`。记录真实箱型/尺寸/顺序、层位/区域、成功数、停因、逐阶段准备与执行耗时。

本计划的控制矩阵是有限行为一致性验证；live 的单箱/三箱为各单位均通过的 AND 功能门，不设总体成功率估计，不宣称可靠性门限或容量上界。只有实际跑完获准长序列才报告该序列的装箱结果。用户尚未冻结可接受单元可靠性，因此不以少量连续通过声称可靠性达标。

## 7. 维护成本与防再发

| 潜在后果 | 约束和验证 |
|---|---|
| 规范化过宽掩盖真实改动 | 专属 atlas 复用身份；保留 raw 认证；C3–C14 负控；未知资源 fail-closed |
| 源工件被重新贴标签，失去采样谱系 | 源 NPZ/YAML/MD5/qualification 原样绑定；v2 显式离线迁移，不自动重签 |
| launch 与 prepare 两套逻辑再次漂移 | 同一身份函数、真实 loader 预检、实际启用检查；A6 专测假匹配 |
| required 改坏正常可选用户流程 | required 仅实验显式选择；optional/disabled 保留且有具名状态；不全局改默认 |
| 资源递归摘要影响启动时间 | 每个已解析文件单次读取；记录数量/字节/耗时；不扫描整个 install；缓存不替代内容校验 |
| atlas 有效被误称作产品可达 | 当前场景/载箱认证不变；carry 对照单独记账；不把采样先验当硬可达门 |

本次把规则放在 `docs/architecture/validation.md` 的既有身份章节，自动化先保留可复现审计，未来在真实加载边界落 C/A 行为测试；不再创建重复 skill 或额外层层合同。

## 8. 本次执行证据与复现

九项审计仅是本案路径差异核对，不是生产 canonicalizer、atlas 授权或运动验证。其中 `consumer_records_refusal` 字段实际只检查 launch 记录的拒用状态；真实消费者的拒用还须核对 trace 中 `ATLAS_REFUSED_ONLINE_IK:ValueError:atlas reviewed runtime identity mismatch`，该项由 `verify_review.py` 单独核验，不以 launch 代替。读取的安装资源随时间可能变化，必须先核对 `audit01.json.inputs` 中摘要；若原路径丢失或字节变化，不能用当前文件冒充原输入。

```bash
python3 docs/status/evidence/g12_atlas_binding_review/20261124/audit_binding.py \
  --run docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/coverage1 \
  --analysis docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/ANALYSIS_candidate_selection.md \
  --output /tmp/g12-binding-independent-audit.json
```

预期：exit 0、`passed=true`、九项全真、引用资源 SHA 与本计划一致。输出路径必须不存在，不覆盖 `audit01.json`。本次实际首次调用的 stdout/stderr 已存 `audit01.log`；零 ROS 调用、零仿真、零候选扫描。

本次验证实得：九项审计通过；`verify_review.py` 的十九项输入/历史绑定检查通过，真实拒用位于 prepare trace 第 0 行；角色文档检查 1/1 通过。旧 REPORT 仍与其原 manifest 的 `1c93aa7ab051cf8037cb93f4d15dc4036dffe3381c811a016f2e0cfad909c4ec` 一致。复核结果是新文件，不增补或覆盖旧 manifest。

来源：`docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/{ANALYSIS_candidate_selection.md,REPORT.md,coverage1/runtime/launch.json,coverage1/runtime/robot.urdf,coverage1/runtime/robot.srdf,coverage1/driver/prepare_trace.json}`；消费者为 `src/luggage_planning/luggage_planning/joint_operation/{atlas.py,certification.py,prepare_node.py}`、`src/luggage_planning/luggage_planning/atlas/proposals.py`、`src/luggage_gazebo/luggage_gazebo/operation_launch.py`；资源身份参考 `src/luggage_description/luggage_description/deploy_manifest.py`。
