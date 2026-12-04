# OCC G4-A 边界修复与验收补齐执行计划

- date: 2026-10-27
- parent: OCC-QUERY-INDEX-20261025
- subtask: G4-A-ISOLATED-CORE
- base_revision: 8a372dee94a3fe09fa8634b54c7b24780c6d04b2
- intended_owner: eng/claude/glm-5.3
- status: approved
- generation: 3
- dispatch_ready: yes
- authorization: 用户明确“同意计划，并派发任务给claude”；批准本代合批及严格CURRENT合同，授权M0-M5修复与无运动验收，不自动启用G4-B
- predecessor_contracts: 1c0049d4; bcaa882165ac72eb94b3491ba7d6fd25b1908fa2
- review: docs/status/evidence/occ_owner_b1/occ_block_incremental_g4a_g2_20261026/review_8a372dee/REPORT.md
- scope: 查询会话/健康门、导出队列/生命周期、验收采样与故障触发；不启动装箱

## 1. 目标、范围与裁定边界

目标只有一个：使现有增量写入与隔离查询具备可证明的身份一致性、故障边界和完整成本证据，然后交接 G4-B。保留已完成的融合加速、dirty 累积、块复用和独立进程，不重新设计 OCC。

允许修改：cargo_map_read_facade、replica 的发布/会话/健康接口、export/hook 的队列与控制状态、对应 typed 服务薄接线、定向测试、现有 isolation CLI/指标及故障脚本。优先复用既有会话 registry、分页和错误码；有缺口时增加窄模块，不继续扩充 mapper。

不修改：融合数学、射线/点数限制、占用语义、ULD hull、分辨率、placement/路径认证、lease/心跳拓扑、共享 install、生产分支。五项 JIT 候选不纳入本轮。无 Gazebo/MoveIt/机器人运动。

8a372dee 的原始结果与 FAIL/未测记录全部保留。总 PASS 及 B 解锁由 reviews 核验，不由 owner 的性能摘要自动决定。

### 1.1 本代已批准的合批语义

用户已批准“事实逐笔提交、导出可合并到最新状态”。以下合同在 generation 3 生效，仅替代前代禁止导出合批和逐身份送达的相关条款，其余正确性、范围和验收门仍继承；不追改 gen2 的结果：

- 每笔 accepted 事实仍有独立 commit_id、完整身份、commit_monotonic_ns，不丢融合更新。
- 被替换的导出任务不宣称其历史快照已经 READY。分别记录 exact_visible、coalesced_into、timeout/export_failed。
- 合批目标是把累计事实的最新快照送达，不承诺每个历史状态都可供规划读取。请求一个从未发布的身份必须具名失败，绝不偷偷替换为最新身份。
- 合批传播延迟定义为每笔提交到首次覆盖它的成功发布代 READY 的时间；必须有显式覆盖映射。另报 exact-delivery 覆盖率及 exact/coalesced 数量，不能仍称全部“该身份到 READY”。
- producer/epoch/geometry/schema 不同的任务不得合批；reset 前后分组，旧世界结果不能被新世界 READY 冲销成成功。
- CURRENT 与 pinned 查询合同不随合批自动改变。默认保持原协议：已知新 head 时 CURRENT 拒绝；合法旧 pinned 在同世界且未超过 2s 的界内可读。若希望 CURRENT 允许有界旧图，须另明确批准，不能在实现中顺手改变。

本代只实现批准的最新状态合批策略，不实现第二套可切换旧策略。每笔提交按 exact_visible/coalesced_into/timeout/export_failed 完整记账，正式传播门采用上述覆盖代首次 READY 定义，同时单列 exact-delivery 结果；不能称所有历史身份均已可读。

CURRENT 保持严格读取：已知新 head 即拒绝；有界旧读只限合法同世界 pinned，2s 上限不变。实施按 M0-M5 顺序推进，无需再次等待相同合批裁定。

## 2. 开始前的冻结与交接

1. Claude 确认旧计时/故障任务已退出，记录工作树 SHA、dirty、在途进程；无关 agent 工作不清理。
2. 从 8a372dee 建独立修复 worktree，或在确认独占且干净的现有 worktree 继续。所有产品/测试提交成链；中途不 cherry-pick 未登记实现。
3. 创建 `review_8a372dee` 同级的新修复证据目录，不覆盖探针与历史 JSON。记录基准 b33 的源码/安装身份。
4. 先验证当前缺陷测试确实失败，保存失败输出；随后修复同一测试。测试用事件屏障/可注入时钟，不用 sleep 猜竞态。
5. 本计划冻结为 generation 3；正式派发线程绑定本文件的精确提交SHA。G4-B继续dispatch_ready=no，待本代通过后reviews重新绑定。

## 3. P1：固定快照与 typed 服务生命周期

### 3.1 输入输出与所有权

| 接口 | 输入 | 输出/不变式 |
|---|---|---|
| acquire_query_snapshot(expected, token) | CURRENT 或完整身份、已有 token | 精确绑定一份不可变 Snapshot 的 handle；身份/世界错误具名拒绝 |
| resolve(token, identity) | 会话 token 与请求身份 | 返回绑定对象；不能返回 replica.snapshot 的当前值代替旧对象 |
| close(handle) | 既有 MapQuerySnapshot 调用约定 | 幂等释放本会话引用；不关闭 replica、不修改事实 |
| publish_complete(snapshot, identity) | 已验证完整代 | 原子注册新代；已取得的在途读仍使用旧对象 |
| read_health() | 无 | 不可变控制/身份/传播状态视图，不暴露可变内部 dict |

registry、引用计数、token secret、保留代集合全部私有；通过上述专用函数变更。优先适配现有 owner 的 session/expiry 语义，禁止直接复用一个可写全局 latest 指针充当所有句柄。

### 3.2 实现约束

- 修正 provider.close 的参数契约；typed 服务 finally 的释放失败也必须具名返回/记录，不能掩盖业务异常或使 callback 无响应。
- 单次 operation 开始取得稳定引用，结束释放。跨请求分页沿用同 token/identity/cursor，禁止中途追随新代。
- 两代保留与 5s token 语义照原合同；过期后新请求失败，但已经开始的合法调用不能被回收一半。
- producer/epoch/geometry 切换使旧会话失效；不得把旧 token 当新世界 token 接受。过期、错身份、篡改 cursor 保持原具名错误口径。
- 活跃旧代超出资源预算时应有界背压/拒绝，不许删在用对象，也不许无限保留。

### 3.3 必过测试

同一旧句柄跨新代发布：身份与所有查询内容始终对应旧代；分页连接后等于旧代全量结果。close 两次无异常、无负引用；typed 四个服务 release_after_query=true/false 各覆盖成功、业务拒绝、异常路径。旧 token 过期/逐出/reset/producer/geometry 切换具名失败；并发发布 1000 更新×3 固定 seeds，单响应无混代、被持有对象逐字段不变。每个用例都必须失败于原实现或证明覆盖明确行为，禁止只断言源码字符串。

## 4. P2：健康与传播时钟

分开记录四种时间/状态：owner 真实 commit 时刻、published 时刻、receiver READY 时刻、控制 heartbeat 时刻。head tick 只能刷新 heartbeat，不可重写某笔提交的真实 commit 时刻。

| 条件 | 行为 |
|---|---|
| 无 snapshot / 无 head / malformed head / 控制失联超过 2s | 所有新查询具名失败 |
| 持久 UNAVAILABLE 或 RESYNC_REQUIRED | 新查询具名失败；不把遗留 snapshot 当健康证明 |
| 正在合法接收下一代 | 稳定旧 pinned 能否使用按原同世界/2s界判断；不读取半代对象 |
| head 与本地同完整身份、控制健康 | CURRENT 可读，即使地图长期静止也不按地图年龄误拒 |
| 已知新 head 且本地落后 | 默认 CURRENT 拒绝；旧 pinned 按原界限，不靠新 heartbeat 延长 |
| producer/epoch/geometry 不同 | 不允许旧 pinned 跨世界使用 |

维护“最老尚未完成传播的 accepted commit”或等价不可被 heartbeat 重置的 lag 起点；后续连续提交不能将该起点滚动到现在。重同步失败重试上限保持每 episode 3 次、0.25/0.5/1s、总 30s；错误只能在对应恢复验证后清除。

必过：fake-clock 下静止健康图连续 60s 可读；停止控制后 >2s 拒绝；持续新鲜 heartbeat 但传播停 10s 必拒；缺 head/损坏 head/READY 残留+UNAVAILABLE 均拒；同世界 pinned 的界内/界外、世界切换都测。命令时间使用同机 monotonic_ns，跨重启纳入 incarnation/boot 身份，不以墙钟校正推算延迟。

## 5. P3：导出队列、合批与关闭

### 5.1 状态机与接口

使用短锁/condition 保护 queued、in_flight、失败恢复、closing、seq 分配。所有 JSON、hash、编码、磁盘 I/O 在锁外。唯一编码工作者；不新增每提交一个线程。

`offer_committed(snapshot, change_set, commit_record)`：只处理不可变引用与有界元数据，返回 ACCEPTED/COALESCED/具名拒绝，不能假称 READY。按批准策略：同世界已排队项可替换时，先尝试合批再判容量；一笔在途+一笔等待不应因新 offer 必然拒绝合批。

合批脏集取累计并集，provenance/metadata 变化标志逻辑 OR，任一要求 FULL 则 FULL；保留 force_full、删除项和 frontier-only 依赖。不能只并 block IDs 而遗漏非块载荷。累计只相对最后成功发布基准；编码失败后脏集不能清空，需要有界重试/显式 FULL 恢复。

新提交被拒绝时仍更新“事实最新提交”观测面，明确未传播区间；不能让 head 假装事实停在上一笔。即使没有下一笔写入，失败恢复机制也必须使最终 accepted 事实可见，或持续具名失败，不能静默永久漏掉。

`wait_pending(timeout)`：queued 为空、in_flight=0、无未解决失败/恢复任务才算完成；超时/失败返回明确结果。`close(timeout)` 停止接受新 offer，再有界排空/退出；encoder 未退出时返回关闭失败并保留 owner 锁，不能允许第二个 owner 写同根目录。

### 5.2 必过确定性矩阵

- 第一笔停在编码屏障，第二笔入队，第三笔 offer；批准合批策略下第三笔必须合并，最后 snapshot 为第三笔，dirty 覆盖全部累计变化。
- 仍在编码时 wait_pending 不得成功；释放屏障后才能成功。无任务、编码异常、队列等待、关闭超时分别验证。
- 同块连续改变/改变后还原、不同块、frontier-only、删除、metadata-only、force_full、跨世界切换均对照 source 完整快照。
- publish 失败→新 offer→恢复、最后一笔失败后无新输入、重同步期间新提交、close 与 offer 竞态；引用/owner/seq/覆盖账全部闭合。
- 高并发 offer 只在上游合同允许多调用者时测试；当前唯一 store 写者的关键竞态是 offer 与编码线程，不扩张并发写事实能力。
- 正常 DELTA 不得借 FULL 全重建绕过失败。所有场景固定调度一次即必须通过；三个固定 seeds 补交错，不以连续随机重试替代屏障。

## 6. P4：验收脚本先具备拒错能力

### 6.1 保存原始事件，而非只存聚合值

每笔 commit 保存 id、完整五腿身份、producer/epoch、commit_ns、accepted/replayed；每代保存 seq/base/target、覆盖 commit 区间/集合、encode_start/end、published_ns；接收端保存 received/validated/READY 与目标完整身份。每请求保存 request_id、期望/返回身份、open/operation/typed/close/客户端总时间、状态/错误、是否启动窗。

采集查询状态必须穷尽：成功、具名拒绝、异常、超时、未完成每请求恰一项。`err is None && state != READY` 不得漏计。合法旧 pinned 查询单独标注，不能冒充 CURRENT 成功。原始 JSONL 与 summary 同时落盘，summary 可离线重算完全一致。

### 6.2 指标定义

- 查询 P95：nearest-rank，ceil(.95*N)-1；每组至少 30 完成请求，并单报全部失败/未完成，不能用过滤失败后的 P95 单独签 PASS。
- exact 可见性：逐 accepted commit 到同完整身份第一次 READY；无匹配到 2s 记失败。不能用查询时刻代替 READY。
- 若合批获批：逐 commit 到批准的 covering generation 首次 READY；先记录 exact/coalesced 分类及覆盖关系，再算延迟。每笔提交恰一条终态，丢失/reset中断不以新世界 READY 消除。
- 写入时间：事务入口到提交返回；另报编码/传输/接收后台 CPU 与排空成本。所有后台余活在资源计时窗内；结束不能杀 daemon 掩盖成本。
- 吞吐：实际 accepted/elapsed，同时报 offered、完成、合批、拒绝、积压/延迟分布。用户已放宽 2Hz 生产节拍，不借此改查询/正确性门或隐藏饱和。
- 资源：双进程 RSS 和、PSS/共享页、按唯一对象去重的派生内存/文件/队列/临时 buffer。CPU 时间比不是 CPU 占用率。

必须用合成事件测试拒错：永远旧 READY、丢一笔 commit、重复100次查询同一代、只有29样本、查询拒绝、未知身份、错producer、编码阻塞、故障未触发均不能 PASS。人工构造30个延迟值验证 P95 第29项；exit 0/3/4分别为pass/fail/not_evaluated。

### 6.3 故障注入

| 门 | 触发方法 | 有效性与判定 |
|---|---|---|
| A4 9例 | READY空闲、receiver已读base但未发布新registry、真实请求已进入尚未返回，各×3 | 用 pipe/Event 确认阶段再 SIGKILL；真实客户端2s内完成或具名失败，writer正常；30s内恢复并完整快照等价 |
| A5 60例 | 原10类×initial FULL/DELTA×3；在receiver读取目标前布置故障 | 必须记录目标seq/对象hash/注入id与对应检测事件；单纯观察READY不算检测成功；快速自愈需检测+恢复事件链 |
| A6 9例 | 实际writer进程重启、epoch reset、geometry改变各×3 | 验证新incarnation/完整身份、旧token拒绝、冷FULL全字段等价；不得比较不同长度tuple充当world切换断言 |

重复与合法旧乱序是幂等门，不能要求伪造错误；恶意同seq不同内容需拒绝。ACK丢失检查引用/资源/背压，不强行要求同一种RESYNC。对照范围包括所有块的 evidence/frontier/members、summary、surface、identity，不只一个ROI digest。

未命中触发阶段记无效尝试并保留；每 case 最多5次触发尝试，仍未命中为not_evaluated。不能反复重跑一个有效FAIL直到PASS。所有有效case要求100%合同正确，这是固定场景逻辑AND，不宣称量产长期可靠率；异常为正常READY的负对照必须导致判门失败。

## 7. P5：代表组与性能门

### 7.1 环境与版本

复用 `scripts/g3/occ_query_eval.py isolation`，将已有薄dispatch正确接通；新增参数/命令先通过行为测试，不能只提供--help。独立 colcon build/install，不触碰共享install。基准/候选分别干净启动，记录源码、二进制、Python/NumPy/Numba/ROS/IDL、JIT cold/warm、CPU/affinity、FS介质、输入hash、外部负载。

重计时串行持有 `/tmp/elfin-occ-backend-perf.lock`；不能与OctoMap线争用。startup无运动预检最多30分钟，和正式计时分开。有效产品失败保留，不归类脚手架消除。

### 7.2 冻结门表

| 项 | 负载/样本 | 阈值与输出 |
|---|---|---|
| A7查询 | 部署1cm倒角，0/20箱×D0只读/D1写重叠；3warm+至少30请求/组 | ROI P95<=100ms、max<=250ms；真实typed ROS往返与facade核心分列；状态逐请求闭合 |
| 可见性 | D1每组>=30 accepted；commit/READY全程采集 | 按§1批准模式 P95<=1s、max<=2s；超时/未知/未送达均留分母；非D1组记N/A |
| A8完整写 | 1cm/0箱/30k/outside .5/cross0；20箱/.9/.5；3warm+30 b33配对 | P95<=1.10×b33；max<=1.20×b33max+20ms；raw、实际输入统计、所有后台成本单列 |
| A9/I6 | ROI/distance/surface各30 on/off；以上及故障窗资源峰值 | P95 on/off<=1.10；RSS和<=2GiB、派生<=512MiB；采集零丢/错join；init/reset<=30s |
| 增量门 | 原I1/I2全部样本与边例，I3/I4原矩阵 | 原身份/值/排序等价；未变块复用；最终版本验证，不以旧SHA绿标推断新实现 |

复用原 workload generator；核对 outside/crossing 生成含义、点数、ray数及实际观测统计，不用同一全内部均匀云替代。cold 单列且受原max门，JIT编译不得暗中排出启动资源窗。

D1正式 offered profile沿用明确冻结的原测试配置；另外可记 back-to-back 最大可持续能力，不互相替代。2Hz若容量失败如实报告为压力profile结果，不自动等同生产不可用；不得擅自删除失败、改频率后沿用原PASS名义。正常压力下频繁CURRENT拒绝若暴露严格读取策略与更新节奏冲突，作为明确的可用性问题回报，不靠允许陈旧读取修饰指标。

先跑§3-6离线/无运动服务正确性，再代表组；代表组有效失败就停止B，不烧全矩阵。性能优化只针对这一轮互斥分段账定位的范围内热点，不再开通用优化清单。

## 8. 命令与工件清单

以下 isolation 命令是继承协议要求的最终入口；实现时先验证实际接线，不表示当前版本已经支持所有语义。`$EVIDENCE/$INSTALL/$BASE_INSTALL` 在manifest固定为新目录及独立构建路径。

```bash
python3 scripts/g3/occ_query_eval.py isolation --stage codec --seed-start 0 --seeds 10 --transactions 100 --out "$EVIDENCE/a_codec"
python3 scripts/g3/occ_query_eval.py isolation --stage faults --repeat 3 --install "$INSTALL" --out "$EVIDENCE/a_faults"
python3 scripts/g3/occ_query_eval.py isolation --stage representative --warmup 3 --repeat 30 --install "$INSTALL" --baseline-install "$BASE_INSTALL" --out "$EVIDENCE/a_rep"
```

每个stage必须验证命令参数确实控制fixture/样本/安装/输出，失败exit非0，旧目录拒写。pytest按模块归属增加focused tests，再跑原G4及服务合同回归；测试清单与节点ID完整保存，不用仅tail输出替代日志。

| 边界 | 常态证据 | 失败触发/留存 |
|---|---|---|
| commit→offer→publish | 完整身份、时间、覆盖账、工作计数、队列/在途状态 | 拒绝/漏代/超时保存操作输入、源快照manifest、dirty及待处理项 |
| receive→READY→query | 验证事件、引用/token、原请求/响应、状态时序 | 错内容/错身份/过期读取保存对象与重建输入、cursor/session轨迹 |
| fault injection | fault_id、注入目标、barrier ack、检测/恢复原因 | 未触发也保存；前10s后5s窗口，不靠最终READY覆盖中间失败 |
| 成本/资源 | raw时延、CPU、1Hz RSS+分配/映射/回收峰值 | 超限完整样本与后台排空记录、阶段计时闭合 |

沿用每run8GiB/总32GiB，超额具名停止，不删除失败对象腾挪。原始记录可离线重算门表；证据缺失not_evaluated。报告分别标直接观测、代码机制、尚未证实的归因。

## 9. 提交与收口顺序

| 里程碑 | 交付 | 允许进入下一步的条件 |
|---|---|---|
| M0 | 已批准合同复述、基线、失败测试、接口清单 | 无隐含语义变更；Claim绑定generation3及精确plan SHA |
| M1 | 会话/close/健康修复 + focused tests | 原复现反例全拒；typed成功/失败/释放行为正确 |
| M2 | 队列/在途/恢复/关闭 + deterministic tests | 覆盖账/dirty/source等价、无premature drain/双owner |
| M3 | 统一测量与故障脚本 + 判门负对照 | 每个坏实现/坏事件样本都会FAIL或not_evaluated |
| M4 | 同SHA A门、资源与差分证据 | 缺失项逐项补齐；所有继承强制门有可追溯结果 |
| M5 | A Result + reviews Binding | 才启用G4-B，绑定精确SHA与独立install；不等于n=3通过 |

B保留180000事实对照、316旧回归及新增合同、18查询、72写、198取证、18placement/612对、120s×3并发与资源门；涉及用户已放宽节拍的解释先冻结新版，不在评分中改。B不修改被测产品，失败退回A修复再重新绑定。

本文件为用户批准的generation3派发规格；派发线程为执行与生命周期权威记录。批准计划不代表产品修复已完成或任何验收已通过。
