# OCC G兼容 G2：补缺口与证据复用计划

- date: 2026-11-06
- status: proposed_not_dispatched
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCC-GRID-CONSUMER-COMPAT
- generation: 2
- owner: eng/claude/glm-5.3
- previous_plan: c7039905cd9c186f27904a975ba93762ec5a49fe
- product_grid: 3b614c27（派发前解析完整SHA并核对产物）
- product_octomap: cbdd5364206dca70c89c251b43c681c708e0c5cf
- tool_reference: 26f59db3（V10；非产品基线替代）
- dispatch_ready: no

## 1. 目标及不变项

关闭A0实际哈希核验、R03-G/O、R12-O；对R05-O作有边界的诊断及当前候选验证，不尝试把run02改成PASS。G1保持blocked历史结果；本计划是更高generation的提案，不在已关闭任务里偷偷改验收。A0–A5含义、非法授权零容忍、30s整链截止、旧版输入/policy/消息语义不变。

不优化Python性能、不扩大场景、不重跑长稳、不实机、不合master。freespace-g2历史工件skip维持具名非必需，不为本轮去重建历史战役。160个V1已通过case优先复用，是否复用由实际依赖变化决定，而非预先承诺全部有效。

## 2. 改进执行方式

先离线再活链；一次准备好两个链驱动和必要取证后统一冻结；最后一次针对缺口的正式补测。禁止修一点就再跑2.5小时全套。新工具支持按唯一case ID执行与显式证据覆盖表，不能删EXPECTED或以只选通过case改变分母。

| 包 | 责任与依赖 | 具体工作 | 完成判定 |
|---|---|---|---|
| P0 版本/复用清单 | 同一owner；无依赖 | 固定G/C产品源与安装hash；区分历史采集T、V10判官、新采集T、新判官；列每必需case来源及实际依赖 | 每case来源唯一；复用依据可核验；旧失败/未评不删除 |
| P1 A0 | 依赖P0；离线 | 实际源、安装、输入和配置的字节hash复核接入正式judge | 好包通过、已损/缺失/串包/未覆盖加载文件拒绝；历史不能证明的项保留NE |
| P2 R03双侧 | 依赖P0；不依赖P1实现细节 | 实现真实typed acquire/read/reset/resume/release链驱动 | 两侧分别命中reset前持有旧handle及reset后resume/交付边界，旧载荷不可授权，新链健康恢复 |
| P3 R12-O | 依赖P0 | 定位当前producer、桥client及consumer重连，保存DDS端点与请求身份 | 同测试域内生产者重启后真实桥→真实消费者恢复，旧结果不授权；非只confirmed epoch |
| P4 R05诊断 | 与P2/P3共享证据基础设施 | 检查run02现存材料，验证多代日志覆盖并复现原事件序列 | 根因有证据则修复；未定位明确保留，不能称非产品瞬态 |
| P5 冻结与有限补测 | P1–P4的工具准备完成 | 新T冻结、正式判官自测、目标case及受影响回归、最终离线合并判定 | A0–A5按原合同可计算，缺口不隐去，最终是新候选结果而非修改run02/run03 |

单owner端到端实现/测试/提交，不派第二个测试角色，不新增并行agent。P1可先完成并对旧归档出独立判定，不能因此提前关闭整体任务。

## 3. A0：实际字节和历史证据严格分开

### 3.1 核验对象

结构合法后逐项读取实际载荷计算SHA256：G/C/O源码、真实加载的Python/共享库/可执行文件/消息IDL与依赖、T脚本、输入点云/TF/robot夹具、展开配置和policy。记录expected/actual/hash_status、大小、归档相对路径、逻辑角色和完整package名。每个实际import/动态库路径须有清单项；运行时环境/PYTHONPATH/overlay探针与该项绑定。

现freeze._install_files将多个package文件都用相对package根路径作为同一dict键，存在同名项覆盖风险（例如不同包的CMakeLists或share路径）。P1先改为`side/package/relative_path`或分层map，重复逻辑路径直接FAIL；不要拿非空清单当覆盖率。检查安装通配是否遗漏lib子目录、动态库、消息type support，按实际加载闭包核实，不能只挑.py。

归档必须真实包含字节，或引用经过固定hash验证的只读内容寻址存储；只指向易变/tmp目录不足。符号链接记录link本身和最终内容，解析不得静默跳过目录或逃逸到未声明依赖。pycache可按现有规则排除，但禁止运行孤立pyc代替清单中的.py；不把后来生成的缓存变化当产品变更。

### 3.2 时间真实性

现在计算的文件hash只能证明现在的字节。旧run只有在当时保存的工件、冻结hash和实际加载记录能够闭合时，才可离线升级A0；若package键覆盖、缺原产物或缺运行时身份使历史完整性不可恢复，旧A0继续NE。不能重新build后反向声称旧run加载的就是新产物。

新增核验器与原freeze生成器实现分离：judge不接受生成器写的PASS/proble ms声明作证，不改expected，逐实际载荷核算。在原12变异及接线族中覆盖单字节损坏、缺工件、同名package替换、未声明加载路径；这是A0现有要求的具体接线，不新增产品case。

## 4. R03：验证旧句柄的完整生产链

每后端在冻结S-free上：

1. 真实integrate至VALID并取得同identity的typed query handle；读取至少一页，存handle/epoch/generation/revision/cursor及页载荷。
2. 显式checkpoint证明旧handle已经产生，再调用真实reset；收到明确reset提交/当前状态事件。不能仅用sleep，也不能由工具删除registry。
3. 用旧handle/cursor走该后端真实typed resume/下一页入口。G使用实际公开服务；O按其handle+cursor读取服务语义对应，不虚构与G同名的resume接口。
4. 验证明确expired/invalidated等原生失败，空可授权输出、零旧候选/plan admission。30s内不返回是TIMEOUT/FAIL，不是正确拒绝。
5. 保存并重投迟到旧响应到真实消费边界，证明当前身份检查拒绝；失败payload保留但不可供业务使用。
6. 新epoch观测与新robot后重新acquire/read，完整查询及实际消费者健康正例通过。不能只证明所有请求均拒绝。

旧registry单测保留为局部证据，不能替代以上链。若需要产品改动，单独提交并按第7节扩大受影响复测；不得伪装成驱动修复。

## 5. R12-O：分离生产者恢复与发现/桥问题

准备阶段先用现有日志核实“幽灵端点”假设：保存重启前后实际PID/starttime、DDS域、服务端点GID/节点、client创建/销毁时间、get_snapshot请求/回复status及原生身份、observer有效性和桥输出。STALE要区分地图真实过期、旧服务实例响应、client未重建、clock问题；不能仅凭服务可见或名字相同归因DDS。

正式case从隔离干净组开始，但**重启发生在同一ROS域内**，桥与消费者经历真实断连/重连。不能在reset/producer重启后换一个全新域和全新消费者来消除要测的问题。若产品设计要求显式受控重连，可执行并完整记录；先关闭admission、验证当前producer身份、再从真实快照恢复，不能把两次相同回复当身份真实性证明。

PASS包括：旧结果不能授权；observer重启/重连后的真实query成功；桥发布新身份与generation；C1真实接纳；新robot满足恢复；真实选位/提交健康控制成功。只confirmed epoch不通过。准备就绪等待每次≤120s；业务链仍一次30s绝对deadline。环境阻塞可保留NE，但不能静默延长、切域后称原case通过或无限循环等待发现。

## 6. R05-O：停止以“等再现”作为工作计划

旧run02日志不可恢复就永久保留FAIL+INCOMPLETE_EVIDENCE，不承诺补齐。先离线检查现存请求账本、runner退出码、服务时间、各代进程与日志索引；仅列证据支持的竞争解释，不强选环境原因。

将原R05的已知顺序用真实checkpoint表达：计算开始token→计算在途→reset→新epoch恢复→旧计算尝试提交。在非计分预演确认每代日志独立、未返回请求保留pending/截止状态及客户端/服务端最后阶段；日志落盘flush后再重启/清理。一次健康/故障注入验证捕获有效即可，不新增随机长稳。

安排一次受控R05-O正式验证，不能用N次连续绿替代根因。若失败：保留完整T2，按首个缺失/错误边界诊断，不盲目重跑；若通过：只报告当前候选/该次受控时序满足合同，历史原因仍未定位。历史问题是否影响后续集成由明确风险结论记录，不自动宣布旧bug已修，也不将一个不可恢复历史窗口设为永远无法结束新候选评估的条件。

为限制投入，建议本generation的R05准备诊断预算为2小时墙钟（不含既有正式补测和构建），到限记录已证/未证/下一观测点并停止诊断循环。此预算是本提案的执行上限，不是产品SLA，也不改变失败判定。

## 7. 最小正式补测与复用规则

产品和实际输入/配置/共享驱动均可证明未变，且P1能验证旧证据时，第一轮只计划4个目标case：R03-G、R03-O、R12-O、R05-O；每case含原合同健康控制，不新增case矩阵。使用独立组进程、同域内完成本case重启、末尾组空核验；声明各case独立初始条件。新驱动能按case执行但EXPECTED保持原A0–A5全集，未运行项只能来自明确已验证旧来源，不能默认为PASS。

| 变化 | 最少应重验的范围 |
|---|---|
| 只改离线hash/judge | 全部原判官变异/健康控制及旧归档重判，无产品运行 |
| 只加R03链驱动、R12专属启动/重连控制，其他依赖不变 | 上述4目标case及其健康控制；涉及的驱动行为测试 |
| 改共享runner/client/日志/时钟 | 依赖它的case重评；若影响所有组则不能承诺复用160 V1 |
| 改C1 admission/桥或G lifecycle/query产品 | 实际依赖分析确定V1与V2受影响集、相应pytest和另一后端共同C回归；不能只测修复case |
| 旧A0无法证明 | 缺证明所影响的case不复用；新冻结下重验该范围，必要时全矩阵 |

P0交付`REUSE_MAP.json`，每个必需ID只能有一个权威来源，注明run、采集T、判官T、G/C/O source/install/input/config hashes、是否复用和理由。合并报告是新generation的证据组合，不修改旧run的NE/FAIL，也不声称“单run全部通过”。原合同每个case零违例、required skip=0、真实正例与完整候选不变。

## 8. 实施与验证程序

保留现有七子命令，不再创造第二套工具。先在独立T分支实现P1及所需目标case选择/REUSE_MAP校验功能；CLI具体参数及真实命令必须在freeze前落COMMANDS.sh，不假装当前工具已支持按case选择。judge必须同时核验复用工件与新工件，任何来源缺失则对应门NE/INCOMPLETE_EVIDENCE。

准备顺序：版本/依赖审计→A0离线核验与变异→R03/R12驱动与R05取证准备→非计分预演→统一冻结→受影响回归→目标正式补测→独立judge→四栏收口。阶段失败留原数据；修改代码后新freeze/new_run，禁止覆盖和挑绿。一次正式补测总上限沿G1四小时，提前完成即结束，不为凑时间重复。

A0 PASS要求实际hash及覆盖闭合；A1原变异与wiring全集全拒且对应健康控制过；A2必需G 12ID均具有效证据；A3双后端各consumer40ID有效；A4 O V1及12个V2有效；A5受影响回归/账本/捕获/失败重放完整。UNKNOWN/缺组/NE不计命中，任何真实FAIL优先失败。具体结果码结构化记录，展示字符串不参与gate逻辑。

沿G1 T0/T1/T2载荷与预算，证据写`docs/status/evidence/occ_grid_consumer_compat_20261105/g2_<run>/`；历史run01/02/03和所有判官版本只读保留。取证新增只针对缺失边界，不开启全模块无限日志。失败前5s后5s加完整30s请求、每case128MiB/run4GiB/task16GiB规则不变；新run前计算剩余额度，缺容量停止不删失败。

## 9. 交付与决策

输出：实际哈希核验清单、REUSE_MAP、四目标case及必要回归证据、各自旧run新判定、新generation总判定、R05证据/未知原因说明、确切产品与工具提交。A0–A5均满足可称当前候选兼容验收完成，但历史run02仍FAIL/INCOMPLETE_EVIDENCE，R05历史未定位风险单列；若任一必需项未闭合则继续blocked，不能靠“计划执行完了”转PASS。

优先修验证路径与链驱动，除非证据定位产品缺陷不改G/C。后续共同集成与默认后端选择另任务；性能投入保留，不在本generation兑现旧比值或资源推断。

## References

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/agents/reviews/2026-11-06_1620_occ-blocked-closeout-check.md
- docs/agents/discuss/2026-11-05_1456_occ-grid-consumer-compat-claude-g1.md
