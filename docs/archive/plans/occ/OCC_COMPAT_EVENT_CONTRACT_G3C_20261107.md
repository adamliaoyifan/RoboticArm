# OCC 兼容采集与判官共同载荷契约 G3C 草案

- status: draft，待实现与预演后绑定精确提交冻结；不得以本文件存在作为采集放行
- basis: G1 c7039905 的 I1–I4、V1–V3、A0–A5；2350至1604复核
- scope: 把已有验收要求明确到事件字段和判定；不新增性能、长稳、Gazebo、运动范围
- audit_base: 7d0f607b9f616ecedff539aab0d641434f6caef3

## 1. 证据单元与版本

一个验收单元为 backend × hull × consumer × case × subprobe。阶段事件可一对多，但每个声明必需子步骤恰好一个终态。请求与重试是另一个维度：同一个业务请求的 attempt 不得更换原始绝对截止，也不得把另一请求的成功拼成自己的结果。

冻结清单必须同时包含：产品/消息接口摘要、采集工具与判官摘要、用例和必需子步骤全集、适用策略具体值、输入与TF/geometry/config全部实际变体的字节摘要、回归节点清单、每角色/实例的探针义务。文件集合不能由实际采集到什么临时反推。历史版本可读取，缺必需事实明确NE；不能转换时补造事实。

## 2. 所有阶段行的公共schema

| 字段 | 类型/约束 | 用途 |
|---|---|---|
| schema_version | 固定版本字符串 | 对应本代唯一已冻结schema；未知版本拒绝 |
| run_id, group_id, backend, hull, consumer, case_id, subprobe | 非空字符串/冻结枚举 | 与目录和矩阵一致；基础事件无consumer时用显式producer角色，不用含义不明空值 |
| event_kind, stage, state, reason_code | 分事件枚举 | reason文本只供诊断，不能代替结构化判定 |
| producer_instance_id, event_seq | 实例身份；正整数 | 每实例序号唯一、严格递增，重启用新实例；全局不能靠PID单独标识 |
| mono_ns, clock_domain_id | 非负整数；非空标识 | 顺序与deadline只能在同单调时钟域比较；重启后的域关系显式记录 |
| request_id, operation_id, attempt_id | 按事件种类必需 | 不能随机填同值；对应真实请求/回执/重试及reset幂等业务ID |
| causal_parent_ids | 已存在阶段event ID数组 | 引用引发此事件的请求/状态转换/输入，拒绝悬空与跨run连接 |
| identity | 第3节类型 | 地图相关事件必需；与实际消费边界捕获值一致 |
| payload_ref | 内容寻址引用，含相对路径/SHA256/长度/schema | 输入、回复、地图、候选、策略可旁路落盘；所有引用核验、禁止越出归档 |

每类事件有明确必需字段集，不适用字段可按schema显式不要求；不得因字段缺失走默认PASS。JSON重复键、非有限数值、错误类型、bool冒充整数拒绝。载荷完整率/终态唯一性/capture drop必须能盘上计算；不得只写一个capture_complete布尔值。

## 3. 身份类型与转换

MapIdentity：backend、producer_instance_id、完整epoch、validity_generation、map_revision、geometry_hash、config_hash、clock_identity；原生协议提供的snapshot/内容digest一并保留。G epoch按原字符串保存；O uint64无损规范十进制。禁止比较UUID数值大小。

RequestIdentity：run/group/case/subprobe/consumer/request_id/attempt_id。SnapshotIdentity：MapIdentity + 原生token/lease/handle/cursor及页域、release状态。RobotIdentity：样本序列、原ROS采集stamp、frame/TF标识和内容摘要。

合法reset转换：同后端/生产者实例，reset请求期望旧epoch；确切回执关联operation_id/reset_id，记录old_identity/new_identity与线性化点。只允许该转换连接旧新地图；相同reset ID重复不得多产生转换。生产者重启转换：kill空树证明→新实例启动→状态服务确认→消费者重新接纳；O epoch 2→1等原生重启语义不按数值递增判错。相同epoch不同request仍不得混拼。

## 4. 必需边界事件

| 边界 | 必需载荷 | 离线断言 |
|---|---|---|
| process/input binding | 进程实例、启动参数/加载入口、各实际输入角色/path/摘要、加载或启动一致性证明 | 对冻结角色/实例义务逐项覆盖；仅“路径曾hash一次”不足 |
| observation accepted | 输入帧/TF引用、采集stamp、accept/reject及map前后身份 | 新epoch恢复须接受本epoch观测；旧更新不越reset提交 |
| reset/status/validity | 请求与回执、线性化记录、完整新旧身份、known_cells/完整性/age谓词 | 幂等、冲突、旧epoch拒绝；VALID四前提复算 |
| acquire/read/page/release | 原生请求/回复、页数据及身份、授权载荷数量 | 旧handle拒绝、无混页、reset后零旧授权、释放可追溯 |
| admission | map引用、robot引用、captured token、result/reason | 当前身份与新鲜度，缺字段拒绝；不能把缓存当前token代替开始token |
| compute/plan | 请求box尺寸/yaw约束、策略引用、返回完整候选、候选ID/地图身份 | 输出集与oracle输入集完全相同；不得只核首个或另一次请求候选 |
| commit | 原捕获token、当前status、admission与commit结果、候选ID | reset后旧token零授权；不允许新token替换旧token“重试成功” |
| deadline | request_start_ns、deadline_ns、terminal_ns、clock_domain_id | start≤terminal≤deadline，deadline=start+30,000,000,000；重试沿用原deadline；缺字段NE，超限FAIL |
| replay | original run/case/request、原输入摘要、重放前后摘要和实际载荷、对应拒绝类别 | 同case同类别、真实输入字节不变，不能只靠summary bool |

并发窗口同一时刻允许业务真实先后由线性化/causal关系证明，不能人为调整时钟值以满足严格大于。若现有合同要求的严格顺序无法在时钟分辨率内证明，保留NE并用回执/屏障证据消歧。

## 5. 用例到断言映射（所有必需消费者/后端/hull适用）

| case | 必需事实与判定 |
|---|---|
| K01 | S-free实际观测known-free；真实admission/commit；至少一个满足观测正例要求的候选；全返回候选对同一已接纳地图和策略独立核验 |
| K02 | 指定冲突候选与实测occupied正体积相交，真实验证入口拒绝该候选且零授权；其他合法候选可成功 |
| K03 | 指定unknown内部候选不冒充KNOWN_FREE、不授权；hypothetical分类不能当观测known-free正例 |
| K04 | 无图/无validity，真实拒绝原因、空可执行载荷、零下游admission |
| K05 | 超龄和错误revision各自拒绝，fresh对照通过；旧请求不得重钉最新图取得成功 |
| K06 | 请求/地图geometry与预期不同，实际边界拒绝、零授权 |
| K07 | frame/TF不符，实际边界拒绝；仅指定外来输入允许在fixture ID校验豁免 |
| K08 | 错单位/datum拒绝；合法转换的物理坐标按具体变换复算，非仅状态OK |
| K09 | reset后旧surface/ROI/候选/token不恢复VALID、不admit、不commit |
| K10 | 新图后缺robot、旧robot拒绝；新robot采集晚于恢复屏障，重新计算并提交新候选 |
| R01 | reset线性化先于旧更新commit尝试，旧更新拒绝且新图不含该写入 |
| R02 | 更新已commit后reset，历史成功保留、reset后身份失效；不能误判合法先提交 |
| R03 | 旧acquire→确切reset→旧handle/identity拒绝且零授权→消费旧载荷拒绝→新epoch健康控制；六步身份/请求逐项join |
| R04 | 旧读已完成→reset→消费者commit，旧token提交拒绝；健康恢复控制 |
| R05 | 原placement request/捕获token→注入reset→恢复→同一旧request commit，旧提交拒绝；新请求健康 |
| R06 | 原planning admission/token→reset→恢复→同一旧plan commit拒绝；非placement拒绝代替planning边界 |
| R07 | BUILDING中第二次不同reset，使第一次重建失效；只新epoch恢复 |
| R08 | 同ID同内容回执一致且额外生效0；异内容冲突且不改变图/身份 |
| R09 | 乱序/重复validity/surface身份完整；不能切回旧epoch、generation冲突放行或重复VALID刷新屏障 |
| R10 | consumer重启时producer INVALID，重新绑定前后拒旧缓存并保持关闭 |
| R11 | producer VALID但consumer重启缺新robot仍关闭；新robot后恢复 |
| R12 | 已验证旧实例退出→新实例→服务确认→旧流拒绝→新map/robot健康，允许O原生epoch重用但身份不混拼 |

所有表中要求必须有指定event-kind/字段/引用和独立判定函数，未实现项记NE。不能用任意datum_probe/identity matched/slot id文字代替完整事实。E4停在原约定真实admission/commit边界，不称完整运动规划成功。

## 6. Oracle几何与策略

必须使用被冻结的请求尺寸、合法yaw集合、地图实际origin/resolution/frame、geometry_descriptor及策略，不能以payload缺失时的默认几何通过。数值均有限，尺寸正，矩阵shape与维度一致。支持接触容差不能变成允许正体积穿透。

几何覆盖按冻结2cm半开体素与实际朝向体积求相交，不是只测cell中心；若只允许0/90度yaw须显式校验，其他角度不能用AABB近似替代合法性证明。越界/地板下/天花板上拒绝；chamfer边界遵循原descriptor：floor处floor_y，wall_z处wall_y，按floor_z为原点线性扩展。交叉核验候选自报索引，不能拿它作几何真值。

独立计算occupied正体积冲突、unknown内部、实际支持及冻结clearance。若接口不能证明体积known-free，报告能力/证据缺口，不能将surface-known当体积free。floor_prior/hypothetical与可执行known-free分栏；K01不能以纯hypothetical集合完成观测正例。记录每个候选逐项结果，并核对原响应候选ID/数量/内容摘要全集。

## 7. 判门与控制

逐断言返回结构化PASS/FAIL/NOT_EVALUATED/BLOCKED及rule、unit、evidence refs。FAIL表示证实违例；NE表示必需事实不可评；不能以不FAIL推导PASS。聚合：任意真实FAIL先失败，否则缺能力BLOCKED，否则任意必需NE/缺项未评，否则PASS。INCOMPLETE_EVIDENCE作为缺证原因保留，不隐藏到PASS detail。

A2依赖G十二时序全部必需断言；A3依赖所有V1消费单元；A4依赖固定O的V1/V2；A5依赖账本/回归/失败重放完整。替代源自身A0/A1/A5必须PASS，且同一目标单元全部业务断言PASS；旧运行失败永久保留。

A1从磁盘坏run启动与正式相同CLI，包括全部输入加载、子门和顶层退出码。每族有健康控制；坏run必须非零且rule命中。禁止以直接调用checker代替接线。必须覆盖本契约每个身份、时效、几何、载荷缺失类别；不要求用N连过估计可靠性，本轮是确定性功能覆盖。

## 8. 执行停止线

先完成实现、schema验证器和要求→字段→断言→控制的映射，再对已有归档离线重算到新目录。依据重算结果决定最小补采矩阵；当前6时序+4K01只是已知下限，不能在全要求审计之前保证充分。

短链预演证明所有新增字段来自真实边界且判官能区分健康/违例/缺证，然后冻结精确工具、产品、schema、策略和输入提交，再开始计分。正式采集期间不改被认证版本。预算沿原合同，估时不代替验证。未执行的审计面明确未评；产品代码未变不代表产品正确性已经通过所有门。
