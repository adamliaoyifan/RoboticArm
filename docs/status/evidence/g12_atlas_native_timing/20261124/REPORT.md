# G12 修复与 carry 有界对照收口（工程第 2 代）

产品：`9281eb37c0e8f174335b98dd421f5f85bd30dbeb`。计划：`af5823539de1466fa85a9d9e863e339c948a4ab8`。过程冻结：`replay_freeze.json`。本代补充前代已完成的 atlas 身份/启用修复；前代报告、失败和 manifest 原样保留。

**O2/O3 修复成立；O4 已完成合格的有限对照，结果为两模式均未形成合法 carry 状态。O5 整链 live 继续关闭，不能把代码修复或对照执行完成写成产品通过。**

## 代码与验证

- `atlas_model_identity`：仅规范化指定控制插件参数路径，绑定 13 个 mesh 和控制器 YAML 实际内容；raw 执行身份不变。原 v1 不自动升级，v2 显式迁移且保留原工件资格链。
- 真实 loader 同时服务 launch 与 prepare；required/optional/disabled 明确。prepare 的只读状态必须来自实际 reader/router/hints 接线；required readiness 在 Prepare 前核对它。
- 本代仅新增 native `diagnostics_json.timings_s` 六个阶段及 `terminal_stage`，未改变 IK、绕角、碰撞、预算或成功语义。`terminal_stage` 是最后进入的阶段，**不是耗时根因字段**。
- 当前构建：15 包通过、并发输入漂移零；安装 296/296；受影响原生控制 **26/26**，无失败/跳过/源码产品导入，包含阶段计时的正值/有限值/总和行为检查。
- 前代 459 项精确 ID 回归、185 项受影响安装回归、24 项真实 S20 身份变体、实际 prepare 状态 RPC 保留各自原结果。本代影响仅 C++ 诊断和新增 native 测试；不将旧25项 native 结果冒充本代26项，也不累加重叠用例。

证据：`build01/manifest.json`、`install01.json`、`native_atlas01.xml`、`native_atlas01_imports.json`；前代报告的精确路径见下方指针。

## 冷启动正控为什么失败

使用相同归档 S20、4,092 个 world 对象和一个 attached box、同一已认证局部分支关节位形的 FK 目标、原 0.2 秒预算；固定冷请求一次，再在同进程已初始化状态请求一次。两次结果分列，不覆盖前代失败：

| 控制 | native elapsed | scene_build | 结果 |
|---|---:|---:|---|
| 冷进程首请求 | 0.327843s | 0.323209s | DEADLINE_OR_CHECK_CAP，0 checked states |
| 同进程已初始化正控 | 0.033136s | 0.026770s | EXACT_TARGET_CHECKED，complete=true，2 checks |
| 越限负控 | 0.030491s | 0.026417s | INVALID_QUERY: seed outside joint bounds |
| 注入障碍负控 | 0.081846s | 0.026245s | NO_VALID_IK；接触对明确含注入障碍与 suction_panel |

这证明**本次冷请求的主要开销在场景构建**，已初始化后相同问题能通过。前代无分段日志，不能给其历史耗时补写精确分配；更不能据此推断一般时延分布。历史产品进程在 carry 前已有 local 请求，与纯冷进程不同。本代没有给生产路径添加隐藏预热或重试，也没有扩大单次预算。

原始请求/响应、node 日志均在 `carry_native01/`；`control_progress01.json` 和 `comparison_summary.json` 仅为已保存原始数据的派生摘要。

## 两模式实际对照

两臂使用相同八条 carry 分支、原始 scene/model/目标/预算/约束。路由器重建的 384 组历史目标/种子一致性 <1e-12；native baseline 使用原序列化目标与场景。atlas 模式增加的192个种子均来自真正合格的 reader。

| 模式 | 分支 | IK RPC | 完整 NO_VALID_IK | 记录到碰撞对的响应 | 合法状态 | connection |
|---|---:|---:|---:|---:|---:|---:|
| online fallback | 8 | 384 | 384 | 384 | 0 | 0 |
| atlas enabled | 8 | 576 | 576 | 576 | 0 | 0 |

全部对照调用 native elapsed 为约 0.079–0.088s，未撞0.2s预算。每次均有多次 checked-state 记录，且诊断保存了最后一个碰撞对。**因此不能继续把这批结果归因为“检查器没完成”，也不能把 sampled atlas 的 reachable 标签视作当前载箱状态合法。**

`last_contact` 每个响应只保存最后一对，不是该次全部候选/全部碰撞的穷尽归因。多种拒绝机制可能共存。不能据此声称所有 IK 数学上可解、空间全域不可达、物理装不下或 ULD 满。

原始响应与派生行通过 `native_call_index.jsonl` 逐条连接：964 次新 RPC（4控制+960对照），964 组请求/响应；`(mode, branch, request_id)` 唯一身份全等，不能仅按 request_id 跨模式去重。计入前代1次，**总计965/1024**；连接 **0/32**；执行与前代合计 **98.877s/300s**；两代原生工件 **216,985,292B/256MiB**；本代两个原生子进程均 exit0。无额外重跑、无仿真/计分样本消耗。

## 离线几何补充：筛查机会，非新策略证明

`audit_plane_payload.py` 复用既有15轴SAT，并执行四个解析控制。它组合完整 CollisionObject.pose、primitive pose、归档 attached box 与 exact target；所有体素均验证 world frame，没有把包络二次旋转或把 target 当观测写回。

192个不同分支/heading/point 目标中，**112个存在 payload 与当前保守体素 box 的交叠**，且112个在每半尺寸仅收缩1μm的诊断下仍交叠，排除了只在数值边界接触的解释。其余80个仅在这个 payload/voxel 子集下未发现交叠；不能称为全臂合法或完整路径可达。

该结果支持后续评估“载箱几何便宜筛查前置、穿口目标考虑当前障碍”的方向，但尚未修改采样器。unknown 列与实测 occupied 都可能进入当前保守场景，不能把 voxel 接触统称为物理障碍，也不能通过清空 unknown、删除 occupied 或收紧安全包络来制造通过。

`audit_atlas_seed_fk.py` 另测得192个新种子的FK与精确目标差异：位置约0.079–0.111m、朝向0.04424rad。这只是采样先验与当前目标的差异，**不单独证明失败成因**；native 精确 refinement 仍不可省略。

## 维护与失败记录

- 同一身份实现与实际启用门防止再次因安装前缀静默退出 atlas；版本化负控防止规范化吞掉真实模型改动。
- native 阶段计时防止把冷场景装载、求解及碰撞成本混称为 IK 不可达；原来失败的正控没有被后来的成功覆盖。
- mailbox 官方 start 仍将历史 Claim 视作当前代已认领。本代按既有有锁元数据修复路径追加 generation2 Claim；第一次误用 append_block 的 fields/body 参数产生空 Reply，原样披露保留，无产品编辑/原生调用抢在正确认领前。
- 首次内联 freeze producer 把空字典 source_imports 当成空列表比较而断言失败，未写freeze/未运行native。修正后生产者已保存并检查容器类型和零成员；`freeze_attempt01.log` 明确原内联脚本未独立保存的局限。
- 首次纯离线FK分析误用不存在的 Transform.matrix，失败脚本/日志保留；改用明确 compose/from_matrix 后通过，无新增native调用。

## 下一步与边界

代码修复和 O4 有限对照已完成。下一步应先独立复核本代原始输入与碰撞归因，确定穿口目标生成的修复范围；不先扩大 branches 或盲发下一代 live。在没有新的合法 carry 见证前，原三箱、混合序、容量测试均保持关闭，历史各代判定不变。

指针：

- `docs/status/evidence/g12_atlas_binding_repair/20261124/REPORT.md`（工程第1代原记录，含459/185/24及真正启用控制）
- `docs/status/evidence/g12_atlas_native_timing/20261124/comparison_summary.json`
- `docs/status/evidence/g12_atlas_native_timing/20261124/native_call_index.jsonl`
- `docs/status/evidence/g12_atlas_native_timing/20261124/plane_payload01.json`
- `docs/status/evidence/g12_atlas_native_timing/20261124/atlas_seed_fk02.json`

所有脚本保存在本目录。原始 CDR 原位保留并逐个摘要索引；大批重复场景的原始 replay 工件不再次逐文件装入 Git，避免仓库增长。评测方在同一 evidence 路径按摘要读原始文件，缺任一项须报缺件，不能用摘要替代所缺原数据。`replay_freeze.json` 只授权该次离线原生对照，**不是 live release**。
