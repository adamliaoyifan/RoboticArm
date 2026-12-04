# 2026-11-18 -- GEN3 第二箱吸附故障证据复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

复核 Q-20261118-5 的 attempt03：箱1 COMPLETE，箱2 CARRY_FAULT，箱3 未尝试；
scoped fail / whole-project incomplete 保持。Claude 对失败传播和安全停机的描述成立，
但“传感器流量导致 RPC 长尾”“完全排除重构”“纯验收合同问题”超出了现有证据。
本次仅审查和保全输入，没有修改受测实现、重跑仿真或消耗新的产品案例。

## Observations and mechanisms

审查 HEAD 为 `efb4976b3c19fa114ae3e4395f301b7f5f29e8ef`，加共享树既有 dirty。
`attach_review/verification.json` 记录实际输入哈希及与运行归档的身份比较。

| 结论 | 证据与边界 |
|---|---|
| 失败从刚性连接适配器向上传播 | driver.log 的首条错误与 driver manifest 一致：RIGID_PLUGIN_LOAD_UNCONFIRMED → RIGID_ATTACHMENT_UNCONFIRMED → P04_CARRY_FILTER → ATTACHMENT_BACKEND_REFUSED → CARRY_FAULT。箱2 尚未完成搬运放置，不能归为装箱位置不可行 |
| 单次 RPC 的结果未获确认 | rigid_attachment.py:66–70 配置 ign 请求预算 2000ms、外层 subprocess 预算 3s；stdout 未匹配 true 即抛错。该次错误尾部为空；按源码分支，CLI 以零退出码返回空 stdout。没有保存该调用的 stderr 和起止时间，不能进一步声称已测得“恰好等待2秒”、已证明请求到达或加载失败 |
| accepted=True 不是密封确认 | launch.log:679 是 observer_payload_mask state=1。vacuum_controller_node.py:493 在调用实际后端前进入 pending 屏障；observer_payload_mask.py 的 accepted 是 SetObserverPayloadMask 应答。箱1另有 state=2，箱2没有同类完成日志。attachment_frame_adapters.py:251 前的几何准入可由到达后端的控制流成立推知，但不是物理密封或最终实测抓取确认 |
| 安全拒绝搬运成立 | pickup_box_spawner_node.py:905 捕获插件注入异常并返回 false；vacuum_backend.py:282 起拒绝 P04 放行，runtime.py:299 在可能持箱时返回 CARRY_FAULT。保留拒绝与静止待处理语义，不将未知连接状态解释成未连接 |
| 核心连接文件未直接改动 | 运行 runtime_sources.tar.gz 中的 rigid_attachment.py、当前文件与 6e91741a 字节相等，SHA-256 为 97e00b300623b4b0265849e53a1c3aa70e707a49ceb69ace6ccdb9d17f3cce5a。其余7个审查调用链文件也与运行归档逐字节比较；这不是全环境或间接行为无变化的证明 |
| 数据侧仍有进展 | 重算 box2 execute 末3秒代理窗口：joint_states 279条、最大间隔约0.112s；TF 56条、约0.151s；未屏蔽 optical_points 39条、约0.207s。该窗口不是已测定的 RPC 窗口；不能证明 ign 服务发现、回调或应答健康。窗口没有 observer receipts 或已屏蔽 optical_points，pending 屏障会丢弃云，不能把这解释成服务器停摆 |
| 137MB不能当成10秒链路流量 | observer_box2 summary 的 stored_bytes=137549158 是压缩落盘累计值。ObserverFailureCapture.trigger 后持续写盘直到 close；window_s=10 只控制触发前内存窗口，还保留较早的静态TF。该索引总跨度约172.56秒，不是一次10秒传输速率测量，更不是 ign 通道吞吐量 |
| 证据完整性分层不同 | runner capture_complete=true、missing=[]、residuals_after=[]；driver capture_complete=false、errors=[map]。0155_failure_map_capture_error.cdr 记录身份/有效性不匹配。不能用外层采集完成覆盖内层缺口；该缺口目前不足以解释更早的插件调用故障 |

用户补充的 0.109s / 0.783s 统计没有随本次输入附带精确窗口及计算过程。
本复核保留独立代理窗口的范围与结果，不把不同范围的差异判成矛盾，也不将它冒充服务层测量。

## Upstream boundary review

本机包版本为 Gazebo 6.18.0；已通过浏览工具核对对应上游发布标签，链接、行号和机制
记录于 attach_review/upstream_review.json。shell 下载遇到 TLS 握手超时，未归档完整源码。
该对照解释接口机制，不证明发行包二进制与上游源码完全一致。

- `entity/system/add` 的服务拥有者是 **SystemManager**，并非 UserCommands 系统。
  `EntitySystemAddService` 在锁内入队并应答 true；后续 `ProcessPendingEntitySystems`
  才加载插件。因此 true 不是实际连接凭据，超时/无应答也不是“未产生副作用”凭据。
- 同一互斥锁还覆盖待加载插件处理。因此除了发现、传输、回复等解释，还存在
  服务侧锁等待的机制可能性；本案例没有锁等待/请求到达 trace，不能裁定是哪一种。
- 原生 DetachableJoint 的创建和状态发布位于 PreUpdate，实例内部的重复 attach
  保护不能替代 **插件注入** 的幂等性。重复入队可加载多个实例，发现同名状态 topic
  也不足以证明只有一个实例、绑定正确或请求已经完成。
- 6.18.0 的插件初始 attachRequested=true；该版本 Configure 没有后来版本的
  initial_attach 选项。把插件前移到 spawn 时并非无行为变化：需要处理提前连接、
  carry 时实体替换后的 child identity，以及挂在机器人父实体上的插件生命周期。

来源：[SystemManager 6.18.0](https://github.com/gazebosim/gz-sim/blob/ignition-gazebo6_6.18.0/src/SystemManager.cc#L228)、
[DetachableJoint 6.18.0](https://github.com/gazebosim/gz-sim/blob/ignition-gazebo6_6.18.0/src/systems/detachable_joint/DetachableJoint.cc#L286)、
[初始状态](https://github.com/gazebosim/gz-sim/blob/ignition-gazebo6_6.18.0/src/systems/detachable_joint/DetachableJoint.hh#L129)。

## Attribution and acceptance decision

确认的工程弱点是：一次有副作用的操作无确认时，当前适配器直接退出，没有将
“已提交但结果未知”与“确定未提交”分开，也没有安全地对账并恢复。
这是源码可确定的恢复能力缺口，**不是已证明本次超时的底层原因**。

现有数据不支持测出该服务的时延分布或归因传感器拥塞。ROS bag 有流动、一次
ign model --pose 成功、箱1成功及本文件未改，都不能排除间歇故障或间接回归。
可表述为“未发现该适配器直接代码回归，具体成因仍待定位”。
历史 URDF 问题是 gz_ros2_control 的 ROS 参数服务 future；本次为 ign 动态插件调用。
二者都涉及异步确认边界，但协议和消费者不同，不能据此认定同一底层根因。

这条物理吸附适配器属于本次选中的完整仿真工作流，失败会阻断该范围验收；
它不证明真实硬件吸附失效，也不能被豁免成“非产品原因”后判三箱通过。
冻结运行内部的有界安全恢复，与评测器在 driver 已开始后重跑计分战役，是两件事。
GEN3 禁止的是后者；若要增加前者，应在新版本冻结前实现和验证，不改写本次结果。

## Repair recommendation

1. 在现有适配器边界补轻量记录：操作/箱/实体/插件身份、单调时钟、请求内容或哈希、
   CLI returncode/stdout/stderr、队列确认、topic发现、原生连接状态及每阶段耗时。
   故障触发后保留实际插件/关节状态；不能只保存上层错误字符串。
2. 先验证是否能可靠查询和关联**实例与实际连接**。提交结果未知时先对账；已完成则
   复用当前效果，不再次注入。只有能证明不会重复执行，才允许在总截止时间内重试。
   “topic不存在”不能排除原请求仍在途；没有可靠对账能力时继续保持未知并停机。
3. 联合设计截止时间：CarryFilterClient 当前应答等待15s，内部还含实体替换、RPC、
   插件就绪与两次状态转换。只增大2s预算可能把问题转移到外层超时。
   先测各阶段，再选择与外层取消/迟到应答处理一致的预算；本复核不指定新阈值。
4. 若现有服务无法提供所需身份与幂等保证，再比较前移加载或一个有明确操作身份的
   常驻连接服务。前移加载须证明不提前吸附、不保留旧实体，不直接作为首选补丁。

后续修复的行为用例应覆盖：正常一次；已生效但应答丢失/迟到；迟到入队后再次申请；
确实未提交；插件已加载但未连接；旧箱/重复实例；永久不可用；取消和总截止时间。
检查原生副作用次数、最终身份、无确认时零搬运、未知状态仍保留、迟到结果不会泄漏到下一箱。
离线控制通过不能声称服务长尾已消失；服务边界最小复现属于新的维护验证，之后才冻结新代三箱。

## Prevention and verification

共性经验落在“有副作用的异步命令需要区分接收、执行、确认和未知”；现有
validation.md、debug-evidence.mdc 与 regression-closure skill 已要求测量和全链追踪，
本次缺的是该连接边界的执行记录与恢复测试，暂不再新增通用 checklist 或并列 skill。
对账缺口尚未修复，不能把本次审查或既有455个离线父用例标成其修复验收。

本次仅运行可重放的 review_inputs.py，核对8个调用链文件的归档身份、核心文件历史身份、
原始结果分层与环索引；保存上游版本审查记录与输入哈希。没有执行连接故障注入、live试验或代码测试。
官方项目文档检查结果单列于 attach_review/checks.json；仅新增本评审与复核证据。

## Pointers

- `docs/status/evidence/post_refactor_acceptance/20261118/attempt03/REPORT.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt03/three_box_start01/driver/manifest.json`
- `docs/status/evidence/post_refactor_acceptance/20261118/attach_review/verification.json`
- `docs/status/evidence/post_refactor_acceptance/20261118/attach_review/review_inputs.py`
- `docs/plans/POST_REFACTOR_ACCEPTANCE_G3_20261118.md`
- `docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md`
- `.agents/skills/elfin-regression-closure/SKILL.md`
- `docs/architecture/validation.md`

## Follow-up -- 2026-11-18 16:22 +08:00 -- 根因可识别性对照

用户追问“能定位到根因吗”后，进一步读取原始 execution manifest：第二箱
confirm_attachment 请求记录于 monotonic_ns=5595552929067480，应答记录于
5595558169412240，间隔5.24034476秒。这是外层 ROS 请求记录区间，包含屏障、
实体替换等阶段，不能反推内部 ign 请求的精确耗时。

为检验旧错误能否唯一指认原因，在同机已安装的 ign CLI / transport11.4.2 /
msgs8.7.1 上运行三种不同输入各一次。没有启动 ROS、Gazebo 或三箱战役；
每例独立 IGN_PARTITION，受控 C++ 服务只写模拟效果标记，不加载真实插件。
执行前 plan.json 冻结矩阵、身份、2000ms请求预算、3s进程预算和预期结果。

| 输入 | CLI 实测耗时 | exit / stdout / stderr | 服务端模拟效果 |
|---|---|---|---|
| 服务不存在 | 2.04937s | 0 / 空 / Service call timed out | 无服务、无标记 |
| 服务正常应答 | 0.24961s | 0 / data: true / 空 | 收到请求并写标记 |
| 服务已写效果标记，应答延后3000ms | 2.04937s | 0 / 空 / Service call timed out | 请求及效果在客户端结束前已记录，回调在客户端超时后返回 |

三种控制符合预先条件，两个超时控制的 **exit、stdout、stderr 完全相同**。
自有服务进程全部正常退出并回收。总计8.35秒不是服务时延分布或成功率样本；
它证明了两种不同服务端状态可产生同一客户端观测，并未复现真实 Gazebo 的加载根因。

随后将保存的三份 CLI 结果重放到未改动的真实 FortressRigidAttachment._run；
对两个失败结果还重放真实 attach 分支（仅 model 查询使用固定身份响应）。
源码与 GEN3 归档的 SHA-256 相等。结果均为：_run 丢弃零退出码时的 stderr，
attach 抛出完全相同的 RIGID_PLUGIN_LOAD_UNCONFIRMED:，未进入插件发现或状态对账，
本地 attached_model 仍为 None。这个本地值不是原生世界无连接的证据。

本轮确证的缺陷位置是 rigid_attachment.py:30–34 与 :66–70：
CLI 的业务失败不能用进程退出码判定；当前调用者另验stdout并安全拒绝，但超时诊断被丢弃；请求可能有副作用时，
没有保留待对账身份与结果未知状态。安全停机本身依然正确。
stderr 即使完整保留也不能区分上述两种原因，真正缺少的是服务端/效果边界证据。
只保留stderr能改善诊断，不能单独修复本次可用性失败，也不构成恢复能力验收。

原案例的底层触发原因仍为 **not_evaluated**，不是“已证实长尾”。后续最小原生采集
应在注入前订阅对应原生状态，记录 CLI 完整结果和时刻、当前箱/父子实体/实例身份；
注入后查询实际插件/关节状态。system/info 只列库，不能替代实例查询。
若仍无法区分未接收与未确认，需在 SystemManager 请求回调的进入、获取锁、入队、
返回，以及队列处理/插件 Configure/PreUpdate 效果处记录同一请求身份；
才能把发现/传输、锁等待、加载执行与应答失败逐段排除。
采集属于新的非计分诊断版本，保留调试开销，不能改动或覆盖已经结束的 GEN3。

本次只新增 rpc_controls 的源、冻结条件、原始输出和重放结果；受测实现未改。
证据：`docs/status/evidence/post_refactor_acceptance/20261118/attach_review/rpc_controls/summary.json`、
`docs/status/evidence/post_refactor_acceptance/20261118/attach_review/rpc_controls/adapter_replay.json`。

## Follow-up -- 2026-11-18 16:39 +08:00 -- 现有状态话题的对账裁定

接受优先复用 `/luggage/physical_attachment/<model>/state` 的方向，但它是部分正向
证据，不能提供“未执行”的反向证明，也不能单独保证再次注入的幂等性。

| 观测 | 可以支持 | 不能支持 |
|---|---|---|
| 发现正确发布者和消息类型 | 有实例已到达状态发布者创建阶段；当前 ready 轮询只按类型字符串匹配，能力还弱于完整发布者核对 | 插件已完成连接、实例唯一、该次请求身份与当前实体代次正确 |
| 收到当前身份关联的 attached 状态 | 原生实例报告已创建连接组件；在单次注入、运行隔离及身份有效的约束下可用于原操作对账 | 独立的物理承载质量验证，或对同名重复实例的自动去重 |
| 未发现话题或未收到消息 | 截至观测时尚无可用确认 | 原请求未到达、未入队、已取消，或以后不会执行 |

反例是接口机制允许的时序，不是已观测现场：首次请求已入队但插件尚未配置，
查询无话题，随后补发第二次注入，两个请求之后都被处理。只要原请求仍可能在途，
“先查没有再补发”就存在竞态；延长等待也不能将缺失观测变成取消证明。
若已出现多个插件，同名状态话题也可能混合多个实例的应答。

据此，最小修复方向裁定为 **单次注入 + 有界观测与对账**：

1. 记录当前运行、箱及父子实体身份，并保留一次注入的 pending 记录；外层超时、
   连接未确认或重复调用不能把它清成“从未提交”。
2. 注入前建立状态监听，保留完整 CLI 结果。无应答后允许在既定总截止时间内
   继续发现和确认同一次操作，禁止自动再次调用 entity/system/add。
3. 复用现有原生状态和确认流程，但验证监听就绪、初始单次状态可能漏收、
   同名旧实体、重复发布者及迟到消息的处理。现有 StringMsg 没有操作ID和实体代次，
   关联须由运行隔离、实例约束与本地待确认记录保证，不能仅按字符串 attached 放行。
4. 截止时仍无可信正证据则保留结果未知并安全停止。若以后确需补发，须先证明
   原请求已终结且未生效，或由接收端提供去重；现有状态话题本身不足以完成这个证明。

这个方向可先改善“应答缺失但原操作实际完成”的恢复，不需要新增 ROS IDL；
它不能承诺恢复真正未送达的调用，也不等于已经实现或验证了恢复能力。
与现有15秒外层应答预算及取消/迟到处理一起设计，不在本次评审指定新超时值。

补充证据口径：现场未保全 stderr，故现场空尾与 absent/late_reply 两个控制均兼容，
不能写成现场 stderr 已逐字段核实。接收端消息间隔也仍按其观测范围表述，
不据此证明服务回调线程正常或排除缓冲对时间观测的影响。
本次仅追加设计裁定；不修改受测实现，不运行新控制或仿真。
