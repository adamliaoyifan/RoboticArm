# ST09-I：从 99948e4 收尾至 M3 的执行计划

版本：2026-10-05-v2。核验基点：`99948e4`（主体 `5a9ab4b`），`/tmp/elfin-st09-converge-i`，分支 `integration/st09-converge-i-prep`，核验时 clean。v2 将候选自动换点、同层间距和叠放例外前移为 G3/S6 冻结前的生产门；不冻结仿真候选 ID。

## 1. 范围与完成定义

本文件是既有 ST09-I 的剩余工作执行顺序，不替换已 Claim 的 generation、plan_revision、owner 或验收合同，不新派单。执行 owner 保持 `eng/claude/glm-5.3`。若发现必须改变原验收阈值或任务边界，先提出具名变更，由 reviews 按生命周期 supersede；不得在实现中静默放宽。

当前已有：B/C/D/A 主体、I 97/0 的作者报告、离线 1202 green 的作者报告、CUDA 96×96 最小推理及 18,891 文件根摘要证据。本次检查确认提交、clean 状态和证据字段，不重新宣称复跑全部测试。

唯一近期目标：同一条生产 v2 链在 fresh install 上完成真实 Gazebo 单箱，然后以在线检测尺寸、当前 OCC 和在线候选选择完成 `carryon,standard,carryon` 三箱。候选路径失败必须在同一请求内自动换点；同一支撑层的箱体必须保留配置化 footprint 间距，叠放只对明确 support parent 豁免该水平间距并继续要求充分支撑、无穿透和顶部余量。继续使用 RouteProducer→MoveIt 边→certifier→typed executor；QP、ServoJ 实机认证、通用 carry recovery、全量模块重构不加入本轮。

不把 mock 成功当物理成功；不把 S5 M3 当 ST09-R 或 scored INTEGRATION 成功。三箱是一组 AND：每箱全过才算本组通过。一次成功只证明这次工作负载完成，不估计总体成功率；不临时增加 n=3 连胜门槛。R 保留原合同重复数与覆盖矩阵。

## 2. 一次性收尾：G0（不再扩展架构）

| 当前事实 | 必须完成的动作与行为验收 | 边界 |
|---|---|---|
| `_portal_exit_proof_valid` 检查 scene/q/vacuum，但不要求非空 route/cert；`already_there` 没有新证书 | 出口证明绑定本周期与实际完成的认证出口路线；空证书、跨周期、错 scene、关节偏移 >0.02 rad、缺失/陈旧真空或 reattach 均拒绝例外，零 goto 提交。正例用真实已完成出口证明。already_there 只能继承仍有效的原出口证明，不能生成新证明 | 不新增通用 recovery，不因 corridor 标签放行裸动作 |
| GoTo 活测试用 v1 `_goto_named_pose` 初始化，第二项依赖第一项终点 | 各测试单独运行可通过；准备动作走 V2 或明确的 mock 初始状态配置，不能执行 v1 移动；同一用例内完成移动→到点→already_there 的因果验证 | fixture 初始关节不是生产运动；无需把所有历史 mock 测试重写 |
| `PlanningSnapshot.scene_revision` 新字段不进入现有 digest | 用相同地图、不同 scene_revision 的负例证明独立 scene gate 在 select/verify/admission 拒绝，零控制器提交；已有证据覆盖则引用，不为改摘要格式扩大迁移 | 不凭字段存在就声称绑定完整 |
| B 描述“pending abort 零提交”，实现已 send_goal_async | 对照实际已落盘负例：未接受时 abort 后迟到的 accepted handle 是否仍能运行；若缺覆盖，补可控延迟的假 action 用例，要求最终取消/服务端拒绝且不启动后续腿。不要把本地 future 未完成等同服务端未接受 | admission RPC 缩短检查窗口，不宣称跨进程原子性；执行中掉箱继续要求 terminal/cancel 证据 |

G0 只跑上述聚焦测试及触及模块测试一次。每个缺陷一个复现→修复→验证链，提交干净修复；未触及面复用绑定 `5a9ab4b` 的既有结果。将新增提交和命令记录到既有 S5 SUMMARY，关闭旧审计条目，避免反复发现相同问题。

## 3. Fresh install：G1（一次）

1. G0 clean commit 后记录 `git rev-parse HEAD` 和 `git status --porcelain`；后者必须为空。保存现有 build/install 为具名旧目录或创建隔离构建目录，禁止删除可复用失败证据。正式 runner 使用的 `install-st09` 必须是本次空目录构建输出，无 symlink-install。
2. 新 shell 只 source `/opt/ros/humble/setup.bash`，运行 `colcon build --build-base build-st09 --install-base install-st09`。不得继承旧 overlay 或全局 pydeps PYTHONPATH。缺少 vendor/weights 时从已核验制品恢复，禁止重新联网自举。
3. source 新 install，`ROS_LOG_DIR` 指向可写证据目录；mock domain 通过实际发现选择，不硬占其他 agent 的 domain。日志写入/发现错误须报原始错误，不能伪装“无空闲 domain”然后 skip。
4. `python3 -m pytest tests/st09_parallel/I -q -ra`：全收集通过、0 skip、0 xfail；记录 node IDs 与结果。`python3 -m pytest tests/st09_parallel/{A,B,C,C0,D,E,PD} -q -ra`：每个失败/skip 与既有具名基线逐项比对，不能用数量相同抵消新问题。只执行这一轮完整回归，随后仅改动触及面需要重跑。
5. `VERIFY_ROOT_DIGEST=1 bash scripts/st09_i/verify_semantic_offline.sh --out <新证据目录> --ws /tmp/elfin-st09-converge-i`：fresh HOME、禁 user site、断网条件下 CUDA 推理成功、root/RECORD/模型/vendor 哈希匹配、运行模块来源正确。保留已存在 prefix 原件；不执行 deploy 自举或重新打 tar。
6. 记录源码→安装文件清单/哈希、生成消息与 typesupport、scene/URDF/SRDF、atlas/poses、命令、环境、耗时。核心生产模块必须来自隔离 install。测试脚本允许从 tests 读取，不能改变节点模块来源。

通过条件：build exit 0、I 全绿零跳、依赖套无新增失败、隔离推理证据全正。纯文档新增提交可记录为代码不变的证据提交，不重建所有包；生产源/配置/接口变化使对应安装与运行证据失效，必须重建并记录新 candidate。

## 4. 单箱与三箱：G2/G3

只运行已经实现的 `scripts/st09_i/s5_m3_run.sh`。先检查 Gazebo 独占和前次进程归属；不能让 runner 的清理脚本杀其他人的栈。空闲时才调用。GUI/RViz 关闭，domain 7，deployment 场景 + sim 专用 poses + gz deploy atlas，use_vacuum/frame_runtime 两端开启。不得用实机 deploy 的未测 poses。

在候选 worktree 内用每次不存在的绝对输出路径：

```bash
bash scripts/st09_i/s5_m3_run.sh --out "$RUN_OUT" --n 1 --sequence carryon --deadline-sec 1200
# G2 成功后，RUN_OUT 换成全新目录：
bash scripts/st09_i/s5_m3_run.sh --out "$RUN_OUT" --n 3 --sequence carryon,standard,carryon --deadline-sec 1200
python3 scripts/frame_migration_st09_extract.py --evidence "$RUN_OUT/m3_evidence.json" --frozen "$RUN_OUT/m3_frozen.json" --output "$RUN_OUT/m3_verdict.json"
```

启动 ≤180s、每 session ≤1200s、拆除 ≤90s，恰一个 /clock。单箱/三箱使用相同生产调用面和 judge；若当前 extractor 不支持单箱，先用现有逐箱判定函数出单箱 verdict，补薄 CLI 接口并聚焦测试，不复制第二套物理阈值。

每箱必须有完整请求/因果关联：检测→pick→attach→观测→placement→select/verify→执行→release/detach→认证 exit/观察→实测 integrate/map publish→return。pick/place/观察/命名位都认证且 admission 生效；无 v1 补段、固定槽或 GT 作为在线输入。

每箱物理验收：XY ≤0.04m、abs Z ≤0.03m、drift ≤0.02m、abs roll/pitch ≤2°、中心在 hull、footprint coverage ≥0.40 且分母 >0；无丢载、floor_through=0、n_sensor_occupied≥1、measured integrate 成功、return 成功。GT 从物理释放后独立采样，只进 reference。稠密释放窗 pre/post/settle 各有有效样本，沿用现有冻结采样与速度计算规则；缺流/缺 join/缺指标返回 not_evaluated，不能按零误差通过。

G3 还要求 box ID 唯一、两次 revision handoff 都完整，下箱确实读取前箱提交后的有效新图并避开已有占用。地图仍可异步更新；记录中间 revision 与来源，不能靠暂停 mapper 或强行覆写 revision 满足相等。消费 snapshot 与 CAS 关系须能从事件重建。

G3 冻结前增加两项生产行为门：

1. **候选级失败与自动换点。** placement 返回有序候选；精确 IK、碰撞、Cartesian fraction、excursion、branch continuity、退出路线任一确定性失败只淘汰当前候选，并保存 candidate ID、阶段、具名原因、耗时和剩余预算。后续候选仍在同一请求内尝试；至少用“候选 A 路径碰撞、候选 B 可行”的行为测试证明最终选择 B。只有所有候选被具名拒绝，或预算耗尽且证据列出 attempted/untried 数量时，才允许请求级失败。不得让同一确定性短段重复消耗全部预算，也不得通过增加总预算掩盖候选切换缺失。
2. **同层间距与叠放例外。** 本轮冻结 `same_layer_clearance_m=0.05`，并进入 runtime contract/config hash；未来改值必须新 generation。同一支撑面上的两个旋转 footprint 边界距离必须 `>= 0.05 m`，小于门槛拒绝，等于门槛通过；不得用中心距或未旋转 AABB 代替。上箱与其明确 support parent 豁免该水平间距，但仍要求既有 support coverage、重心/边界、top clearance 和无正体积穿透；与其他非 support 箱仍执行相应间距和碰撞检查。

冻结候选 ID 只可作为 plan-only 诊断输入，不能成为生产 G3/S6 的在线决策。布局扫描可用于发现反例，但正式三箱必须重新调用 placement 和 route 服务，并允许自动换点。

G2、G3 各只要求一组完整成功观察；保留全部失败分母。G2 失败不跑 G3；G3 失败定位具体箱/边界，不为了取绿反复重跑三箱。任何修复形成新 clean candidate，失败原件不覆盖。

## 5. 失败处理与证据（提高每次运行的信息量）

| 边界 | 每次 T1 | T2 失败输入/输出 | 下一步 |
|---|---|---|---|
| 启动/identity | readiness、进程 incarnation、加载路径、首错、前驱相对耗时 | launch 参数、哈希、节点日志、服务类型/provider | 修 wiring/安装后做启动行为验证，不跑整箱 |
| 感知/TF | acquisition stamp、mask/cloud 数、TF join、尺寸 | RGB/depth/camera info/同刻 TF、mask、检测输出；GT 另文件 | 回放采样边界，不调规划器 |
| map/placement | snapshot digest/revision、候选与拒因 | 精确 surface、hull、attachment、候选列表 | 离线重现几何/身份；未知地图不得改成空地图 |
| route/cert/admission | 每腿 joint/trajectory digest、阶段耗时、原因 | MoveIt 请求/响应、完整 timed knots、载荷/ACM/scene、证书、live map/vacuum | 定位建边/认证/RPC；不先调预算 |
| 执行/release/return | controller goal/result、cancel/hold、相位、GT/measured | 失败腿+上下游证据、真空、释放流、实测占据、命名位/出口证明 | 物理问题交物理层，禁止改 XY/Z 判据或伪造落点 |

T2 窗口沿用基线：pre=ceil(2×最大 upstream latency)，post=ceil(最大 downstream completion latency)。无正延迟样本则先以现有诊断采集获得样本，窗口未冻结不得宣称 capture gate 通过。T1/T2 以现有 frame_dump/2、JSON/JSONL、rosbag 格式保存，实测与 GT 独立。

运行前检查剩余预算：lossless replay ≤1GiB/run、≤4GiB 总 campaign；历史容量不清则先盘点，不删除失败数据换空间。6.7GiB Python 归档是部署资产，单独计量，不伪装进 bag 预算也不因 bag 上限重复压缩。capture 健康要求文件齐全、checksum/join 可复算。缺关键失败输入先修 instrumentation，不再花一次物理运行猜同一原因。

每个失败产出一条：`candidate / run / first_bad_stage / observed / competing_hypothesis / offline_repro / next_action`。同一签名连续两次无新证据时停止相同重跑，升级该模块 T3；不升级所有模块日志。T2 durable 后执行既有 stop_sim.sh，记录 teardown，释放资源后再写分析。

## 6. S6/R 制品边界与 S7 关闭

现有 prefix 可复用，不因 C/D 源码提交重打包。当前外部 manifest 避开摘要自引用，已有 root 与最小推理正例保留。补一次迁移验证：从归档解包到新路径（空间预检），验证 archive SHA→extracted root→dist RECORD→同样 offline CUDA 推理。模块路径采集必须使用真实 segmenter 的 vendor/deps 环境，`clip unavailable` 不能作为成功路径记录。保存可迁移 artifact ID/相对 URI + sha/bytes，绝对路径仅为本机 locator。

保留既有归档，不自动删除；按 archive/root digest 去重引用，不每轮复制。冻结 proof 输出应持久化，失败 proof 也保留；禁止 trap 删除唯一诊断目录。解包/运行不能悄悄改 prefix（例如新 pyc）；测前后根摘要一致或拒绝。

最终 S6 候选：G3 对应 clean 源码、匹配安装、scene/URDF/SRDF、atlas/poses、runtime contract（含 `same_layer_clearance_m`）、语义模型/vendor、prefix、事件/judge/采集规则共同冻结。S6 健康排练使用在线 `carryon,standard,carryon`，不指定 candidate ID、不要求最深放置；每箱记录候选列表、尝试顺序、具名拒绝、最终选择、同层实际 footprint gap，或叠放时的 support parent/coverage/top clearance。前三箱中的前两箱仅在 workload、配置、事件和证据窗口完全相同时复用为原两箱健康样本，避免重复 live run。新代码或数据修复使受影响证据失效，按范围复验；不沿用旧候选的物理通过。

I 关闭依据原线程：clean 提交、隔离 build、A–E/C0 与受影响套证据、完整在线 M3、候选切换/间距行为门、证据清单和 lifecycle Result。S7 proof/checker 必须复算候选尝试结果、所有同层 pair 的旋转 footprint gap，以及 stack parent 的支撑与无穿透；候选列表、间距配置、scene/map revision 和最终选择均绑定 frozen hash。S7 不接受冻结候选 ID 或保存轨迹作为生产输入，也不接受“pending 都是既有”当作最终 release。

R 仍按 parallel plan 第7节和 convergence S6/S7 完成 sim/deploy 启动3次、故障/变异/64-case、base1795a69 匹配回归、在线多箱、pre_pick/pre_place、domain42 三对回放（中位吞吐劣化≤10%）、proof 与两个 checker 全通过。既有 64-case/fault matrix 内必须覆盖：首选候选碰撞/excursion/退出失败后次选成功、全部候选失败、同层 gap 小于/等于门槛、旋转 footprint、support-parent 叠放通过、支撑不足和非 support 箱间距拒绝；这些是替换或绑定既有适用 case，不额外扩张 live campaign。兼容且 exact candidate 的 M3 前两箱证据可按严格子集复用；不同安装/profile/workload 不合并冒充覆盖。

## 7. Agent 执行纪律与交接

- 同一 owner 完成 G0→G1→G2→G3；不为每个小修复新增 agent/评审门。本文件不启动并行代理。
- 当前只维护一个活动阻断点和下一条命令。一次发现、一次连贯修改、一次比例适当验证；读既有索引与 SUMMARY，不重新扫描历史 rehearsal 树。
- build 失效按 package 依赖传播；接口改动重建依赖方。大回归在 G1 和最终候选收口执行，普通小修只跑受影响测试；新失败、共享接口变化或新风险才扩大。
- 两个 test pass 不证明生产全链，代码文本扫描不替代行为。记录 count/node IDs/skip reason，不能只报“全绿”。禁止同树边改边做正式验收。
- GoTo/map stale 先记录请求、snapshot、响应和用时。测试中的 settle-map 仅准备受控 fixture；生产异步更新不能靠 sleep/停图消除竞争。
- 不重做已完成 Python 自举、atlas 重采样和 QP工作；只有对应输入 hash 或直接测量证明需重建才启动。
- 每个 gate 完成更新既有 S5 SUMMARY 和 role note；checkpoint 限一页：HEAD/dirty、当前 gate、首错、已排除假设、证据路径、下一条命令。gstack/memory 是辅助，仓库记录为权威。
- 阶段结束切换新会话；无需把整段历史贴给下一 agent。新会话只需本文件、当前 SUMMARY、role note 与单个失败 manifest。

## 8. 执行状态表（初始）

| Gate | Owner | 依赖 | 当前状态 | 完成产物 |
|---|---|---|---|---|
| G0 具名收尾 | claude/glm-5.3 | 99948e4 | 待行为验证/修复 | clean commit + focused tests + 旧审计处置 |
| G1 fresh install | 同上 | G0 | 待执行 | build/source-install hashes + I零跳 + isolation proof |
| G2 单箱 | 同上 | G1 | 待执行 | 独占1箱物理 pass + 完整 T0/T1/T2 |
| G3 M3 | 同上 | G2 | 待执行 | 3箱 AND pass + 两次map handoff + clean candidate |
| S6 制品收口 | 同上，按原I/R归属交接 | G3 | 2026-10-08 用户收口，未签署 | 见第9节 |
| S7 / R | 原线程 owner | I 通过及正式派单 | 2026-10-08 用户收口，未签署 | 见第9节 |

## 9. 2026-10-08 用户收口：S6、S7、R、scored INTEGRATION

用户于 2026-10-08 收口这四项。收口表示停止启动，不表示原合同通过。

- S6 不再做制品冻结、前缀迁移证明或发布健康排练。
- S7 不再开发或运行 proof/checker。
- R 的启动三次、故障矩阵、64-case、回归、pre_pick/pre_place 和三对回放不再排期。
- scored INTEGRATION（`Q-20260929-12`，以及把它绑到 generation 2 的 `Q-20261001-2`）取消，不再派单。
- ST09-I 的一次在线三箱保留。完成定义仍是第1节：一组 `carryon,standard,carryon` 全过即关闭该场景目标。不增加连胜次数，不把这一次写成 S6/S7/R/INTEGRATION 签署。

下一条命令见 `docs/agents/eng/2026-10-08_1713_s6-s7-integration-close.md`。

## Pointers

- `docs/plans/frame_migration_st09_parallel_execution.md`（第6/7节）
- `docs/plans/frame_migration_st09_planner_convergence.md`
- `docs/agents/discuss/2026-10-02_1643_st09-i-production-integration-claude-g2.md`
- `docs/agents/reviews/2026-10-04_0008_st09-i-cda-progress-audit.md`
- 候选树 `docs/status/evidence/frame_migration/ST09-parallel-I-s5/SUMMARY.md`
- 候选树 `st09_contracts/st09_acceptance_manifest.json`
