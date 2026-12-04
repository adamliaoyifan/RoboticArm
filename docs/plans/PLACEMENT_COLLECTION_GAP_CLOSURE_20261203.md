# Placement采集缺口完整闭合清单

- status: audited_not_collected
- plan_commit: dfac5fb3
- scored_revision: 3460810f7d733bd5579f2579a350bd10c87cf932
- purpose: 补齐全部缺口定义，不将清单完成误报为数据已采齐

## 1. 本次审计范围

逐项核对h_recompute_20261203的55个KR，不只查看4项missing。
原状态保留：9 recomputable、28 partial、4 missing、14 not_evaluated；后46项均给出
补齐动作。not_evaluated有些是实验未运行，不是丢数据，不能与missing混称。
本清单是原P0–P2计划的补充，不修改已有报告、算法或历史证据。
原计划的矩阵、采集门、资源限额、顶面后不增观测动作等仍有效。

## 2. 新核实：归档存在，尚未重建为原规划快照

主工作区scored/n5/driver中已逐文件核验：99份ReadCells响应、11份ReadSurface响应、
6份ReadCargoGeometry响应、6份scene响应、5份Prepare请求，共127份，全部与manifest
SHA256一致。详见docs/status/evidence/placement_decision_collection/gap_audit_20261203/archive_inventory.json。
99份分页响应不是99张完整地图。必须连同请求、descriptor、epoch/revision/snapshot ID、
分页覆盖及时间窗关联；哈希只证明字节未变，不证明适配到任一候选。

恢复顺序：manifest逐条绑定request/response→提取snapshot/grid/epoch/revision→
按实际origin/shape/index拼页→检测重复页冲突和空洞→关联surface/cargo/TF→
对照候选冻结输入身份/内容摘要→输出可回放快照。
必须记录页覆盖率、冲突页数、未关联候选数；参与目标检查的区域100%覆盖、冲突0、
身份一致才能使用。完整规划若消费全地图，则全图100%，不能仅用ROI假装完整输入。
禁止拿执行后地图补准备前快照，禁止把sensor-free/model projection互换。
若只有同一时段的另一版地图，只能作诊断对照，不能声称复现原拒绝。

## 3. 完整缺口分组

每组闭合都要：文件路径+SHA、请求/案例映射、字段非空或明确不适用、复算检查结果。
“补了日志代码”不算闭合，必须有实际样本；失败路径没出现则用行为控制证明记录能力，
历史发生频率仍not_evaluated。无法恢复的过去事件永远标历史缺失，新运行不能填成旧数据。

|组|关联KR|必须补齐的内容|
|---|---|---|
|A 时间边界/独占账|T01 T02 T04 T15|恢复父子span和请求/证书时戳；新增native阶段时戳。box4未归属6.67s保留，不按比例摊账。|
|B 证书/轨迹/采纳账|T05 T06 T10 T21|每张完整证书关联plan hash、各leg时长、比较键和未采纳原因；失败认证后仅跟踪合法局部见证复用，绝不复用失败证书授权。|
|C 候选生命周期/调度机会|T11 T12 T18 T19 T20|带时戳记录生成、入池、ready、暂停/恢复、结束和排名；每次选择记录可运行竞争集合与选择原因。未生成空间数量保持unknown，只对冻结有限参考集合统计覆盖。|
|D 全层预算|T14|每次grant/refusal同时记录request/layer/visit/improvement剩余时间与slots/native/branches额度、认证预留、inflight、requested/granted/actual。|
|E 依赖/共享/重复开销|T13 T17|实际rpc_id、attempt/witness key、生产者/消费者与依赖边、缓存命中/合并/失效、唯一blob bytes、重复构造次数/bytes/耗时。|
|F native连接原因与对照|T16 T25 T26 T27 T28|每次调用初始化、端点、搜索、复验、IPC时戳；首失败有序分类、检查数、首解时间、终止；再跑冻结后端/直检矩阵。|
|G 采集可靠性/行为控制|T22 T23 C26|新增emit/writer/hash开销、RSS、序列丢失和引用完整性；执行10类调度控制及8类几何控制，含失败注入。|
|H 释放后几何/实际间距|C01 C03 C15 C27|恢复measurement→command→release→observed→authority→scene身份链；物理参考须有时间配准、姿态稳定及实际collision形状（含上沿），缺资格不填真实间距。|
|I 布局代理原输入|C05|保留计算unusable/fragments/expansion的实际free mask、分辨率、允许姿态、支撑高度与算法版本，独立复算而非抄最后score。|
|J 候选生成/筛除输入链|C06 C07 C09 C16 C18 C19|原始生成器来源和边界ID、EMS矩形、hull erosion、深度切片、支撑重绑前后、去重alias、批筛与拒绝输入hash；96探针逐点准入后才有可行覆盖率分母。|
|K 碰撞几何/格来源/裕度|C11 C12 C13 C14|原始OBB与release/settled变换、hull面类型/法向/角点距离；恢复完整地图并输出实际阻挡格index/bounds/state/source/货物关联；逐消费者margin与体素扩张账，离线单因素复算。|
|L 三时点地图/格来源历史|C20 C21|释放前、top接受后、下次prepare的地图与货物/scene版本；可疑格首次写入、mask、采集时TF、free射线/receipt。先归档恢复，缺源历史再定点采集。|
|M 完整准备/固定候选运动结果|T24 C22 C23 C24 C25|执行原计划10个完整准备和6个固定候选单元；记录正控与近邻完整证书、所有失败/未尝试/未完成、预测运动时长与布局差，禁止用单边成功代替整链。|

## 4. 原55项之外，决定证据能否使用的共同输入

这些是共用合同的前置字段，不另外虚增KR数量：

1. 源码/安装/URDF/工具/mesh/资源真实hash，实际生效profile、seed、stage预算和状态检查上限。
2. 起始joint position/velocity及关节顺序、绕转；抓取/附着身份；endpoint/constraint/ACM/采样参数。
3. 坐标系、TF时刻和变换源；尺寸vs坐标语义；map epoch、grid origin/shape/resolution、surface高度基准。
4. 计时clock domain、进程、parent span、异步等待与在途调用；秒转ns不宣称新增纳秒采样精度。
5. 重型结果原引用、分页/数组形状、所有实际调用的输入输出、迟到和取消终态；近似相同输入不能共用有效性。
6. 运行CPU核分配、原生/采集器并行度、负载、RSS及内存/磁盘额度、写入耗时和丢包/事件序列。
7. 感知尺寸置信/误差模型若未测则明确未测；当前每侧1cm是工程配置，不是校准所得误差界。

以上逐项加入input_inventory/health，不在缺失时用当前默认或另一次运行补填。

## 5. 必须修正的口径风险

- 约3cm来自评分侧相对面的required_clearance，并非已复验的“两箱完整碰撞最小间距”。
  原脚本取两面中geometric_limit=false者的最大值；这不足以证明它们是同一时刻同一对箱的
  实际约束。新增字段pair_checker_min_clearance只在对应碰撞模型/独立margin复算后填写。
- geometric_limit表示要求超过5cm，不是“该面是倒角”的几何类型。必须记录hull面ID、
  法向、截面高度、source/object ID，不能用该布尔值分类所有倒角。
- avoidable_excess在现阶段仅为评分代理超额；actual_recoverable_gap未取得近邻完整证书前为空。
- 参考点没有历史精确匹配，历史admission行数0，均不等于参考点“准入失败0/96”或
  “全部不可行”。必须对96点做实际准入，分母未知时coverage保持not_evaluated。
- 地板/上层、同布局轨迹缩短、身份破同分、数值噪声分别统计；缺轨迹关联不能把空值当0s。
- “证书失败后复用”只允许引用仍有效的局部见证；失败整链证书不授予任何执行资格。
- 未生成空间通常无法计数，不要求采一个虚假的精确分母；用已冻结有限探针集合测覆盖。

## 6. 一次性接线与最小采集顺序

### 步骤A：先恢复历史原始输入，不启动新仿真

审计上述127份CDR及其配对请求、metadata、现有原生输入归档；输出snapshot_recovery.json。
逐D1–D5和G2–G4明确exact/diagnostic-only/missing，不因有文件就声称满足C14/C20。
同批恢复所有plan/leg/证书引用、candidate输入和已有事件时间，闭合A/B/I/J能复算的部分。

### 步骤B：一次补齐共同边界事件

统一事件结构包含request/position/binding/branch/work/attempt/rpc/scene/map身份；
在生产者、调度、native连接、认证与采纳、地图快照边界集中补A–L必要字段。
不逐模块录全部内部变量；只保留每work计数、关键状态变化、唯一输入及限量阻挡见证。
包络、地图、native三处数据均有实际调用关联，避免再次只有汇总计数。

### 步骤C：离线完成可验证部分

按原两计划跑确定性控制、冻结几何探针、完整准备/固定候选和连接矩阵。
共用同一输入库和work日志，结果写原计划KR覆盖表的新generation，旧版不改。
所有试验前冻结配置/命令；失败保留，不用重试覆盖；资源/时间用尽标未执行。
仅场景/证据不足的单元保持未评估，不能换空舱或简化碰撞输入补样本。

### 步骤D：只有历史无法恢复的动态来源才用共享live补采

如C20/C21/H组仍决定根因，沿用原计划最多一次5箱诊断运行，同时采三时点地图、
合格落稳参考、可疑ROI写入/mask/TF/receipt、实际执行和返回终态；不新增观测动作。
预先记录所关注ROI及触发条件。10s前/5s后窗若覆盖不到格首次写入，用轻量格来源索引
定位原时刻，不能伪称已有整场射线；需要更早原始窗则另代说明，不能无限扩大录制。
一次补齐指这轮把已知字段一起接线，不承诺一个live能触发所有失败分支或获得合格真值。

## 7. 完成与未完成的报告格式

输出gap_closure.csv：KR、原状态、缺失字段、来源、恢复/新采方法、run/sample IDs、
覆盖分母、artifact SHA、复算结果、剩余缺口、decision_supported。
本次已生成kr_gap_crosswalk.csv覆盖全部55项，46项有明确补齐动作；它不是采集结果。
真正闭合须有原计划对应的样本和健康门；不适用有具体理由；未运行保持not_evaluated。
本轮只做清单与归档字节核验，没有新增日志、离线求解或仿真。
