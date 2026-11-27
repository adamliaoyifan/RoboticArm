# Seed1 第二箱终止与恢复阶段离线诊断

冻结产品 `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`。seed1完成1箱，第二箱 `PREPARE:SEARCH_INCOMPLETE`；本分析只读已关闭的第二箱driver/journal与冻结源码，不读未来序列，不启动ROS/native/sim，不改受测面。原run manifest为capture_complete=true、missing=[]；完成箱身份没有变化。

## 直接事实：1263.965秒有两个预算所有者

第二箱外层 `box2_prepare` 为 1263.965100 s。只发出 **1次** PrepareJointOperation请求，budget=1200 s、candidate_limit=32。其失败后进入同一拾取任务的独立recovery预算；没有第二次产品Prepare、Execute落箱动作或重新观察。

| 外层阶段互不重叠的分区 | host monotonic秒 |
|---|---:|
| 外层起点到Prepare请求记录 | 2.784512 |
| Prepare请求到响应记录 | 1200.543051 |
| 响应记录到recovery预算建立 | 0.070549 |
| recovery预算建立到外层结束 | 60.566987 |

不能把1263.965 s全部记作同一次1200 s请求超时。`operation_pickup.py::plan` 在初次 `prepare_on_map` 返回后才建立 `RecoveryAllowance`；记录的独立recovery预算也是1200 s，deadline=6401852.280146544。最后一条recovery progress仍剩 1139.441493 s，终止不是该recovery deadline耗尽。

但也不把小额超限隐藏：driver请求边界比1200 s多 **0.543051 s**；响应自报server elapsed=1200.101235 s，多 **0.101235 s**。planner search_finished在请求后 1197.013038 s，距离driver响应还有 3.530013 s。它比记录的upper search deadline晚 2.008717 s，但仍早于driver请求起点+1200 s。

源码 `prepare_node.py` 将预算标为 `diagnostic_watchdog_not_latency_target`，以started+request.budget_s建立截止；末尾仍执行trace JSON同步、序列化/归档、context保留以及再次同步。它是协作式检查，不是硬实时抢占。本证据证明小额返回边界超限及这些尾部工作存在，不能将0.543 s逐项归因于序列化、调度或传输，因为没有各自完整独立timer。该限制与另一个60 s恢复阶段分开报告。

## 直接事实：准备搜索终止在哪里

最终 `SEARCH_DEADLINE`，phase=`upper`，floor_search_incomplete=true；slots=7/32、native=13/64、branches=25/32，未耗尽计数额度。没有incumbent，没有certified-layout记录，没有whole-chain certification调用。只对floor/depth-region1发生native尝试；其他三个记录的floor/upper region没有native尝试。因此不是BIN_FULL，也不能将未尝试姿态判为不可达。

| 口径 | 数量 |
|---|---:|
| nominal及bound/compact accounting位置：尝试/总数 | 509 / 1141 |
| 姿态：尝试/总数 | 676 / 2656 |
| branch accounting records | 4211 |
| admission_refused / native_candidate / geometry_prefilter_rejected / time_deferred | 4076 / 13 / 117 / 5 |
| candidate_scenes和candidate_prefilter阶段调用 | 135 / 135 |
| 有实际预筛metadata的外层检查 | 130 |
| 碰撞证明拒绝 / 无已证明碰撞 | 117 / 13 |
| 内层local solve预筛 / local请求 / native额度 | 13 / 13 / 13 |
| carry_connection阶段 | 25 |

117次几何拒绝均为 `BOUND_PLACE_TARGET_COLLISION`，phase=`place_release`，对象是已完成首箱 `joint-operation-placed:4979babb2614f2f667fe82bf3997c8fd0887ce41d177ad6831e4c2f2ab42f1d9`。这是实际提交的保守payload与场景对象的单向碰撞证明，不等于真实物体所有落姿都不可行。其余5次time_deferred没有完成prefilter metadata，不能与130条已完成检查混计。

| native服务 | 请求 | 响应 | terminal记录 |
|---|---:|---:|---:|
| local | 13 | 13 | 13 |
| connection | 210 | 210 | 0 |
| aperture_ik | 2110 | 2109 | 2110 |
| atlas_ik | 34 | 34 | 34 |
| certification | 0 | 0 | 0 |

aperture_ik唯一无response的调用具有完整 `CANCELLED_OR_DEADLINE` terminal（response_received=false），其请求和terminal已另存 `missing_rpc/`；不是未解释的漏采。connection无terminal记录但有同数response。最终outstanding_rpc=[]。服务调用数、native额度和branch额度保持分开。

| 主要计时stage | 调用数 | 请求内区间并集秒 | 最后native边界后的尾段并集秒 |
|---|---:|---:|---:|
| root/whole_preparation | 1 | 1194.681480 | 267.989854 |
| native_planner/carry_connection | 25 | 648.180185 | 0.000144 |
| candidate_preparation/candidate_scenes | 135 | 264.281918 | 241.154316 |
| candidate_preparation/candidate_geometry | 161737 | 85.343821 | 0.189839 |
| candidate_preparation/placement_frontier | 3420 | 71.202981 | 0.084948 |
| candidate_preparation/candidate_prefilter | 135 | 27.492566 | 24.627496 |
| candidate_preparation/contact_quality | 336 | 16.486657 | 0.217017 |
| candidate_preparation/atlas_augmentation | 13 | 13.008780 | 0.000000 |
| candidate_preparation/bound_placement_admission | 4211 | 8.410770 | 0.500722 |
| native_planner/local_paths | 13 | 5.511221 | 0.000000 |

171594条timing记录在1200.543051 s窗口内并集为 1197.469817 s，原始时长和减并集的重叠为 1144.549978 s，未覆盖 3.073234 s。各stage包含嵌套，不能相加；`completed`仅表示调用返回，不能当候选成功。

最后native边界至search_finished仍有 **267.989854 s**，其中candidate_scenes覆盖241.154316 s、candidate_prefilter覆盖24.627496 s。这里直接证明后段主要在候选场景构造和预筛，不能仅凭最终错误名把它解释成持续native规划或与其他seed同因。接触搜索检查978个proposal，672接受，306为CONTACT_CENTRE_SEARCH_INCOMPLETE；122628次centre检查。contact-quality336批全部完整，672条quality contact全部接受。search evidence明确写 `observation_deficiency=NOT_ESTABLISHED`。

## 直接事实：306次零运动恢复调用

所有调用属于同一pickup_task_id、同一原Prepare request及同一domain；306个action request_id和query_id均不重复，次序恰好覆盖原响应306条unresolved_contacts。全部action status=6、success=false、submitted=false、dispatched_motions=0，未进入observe_after或continue_after。初始Detect仅1次；recovery的290次acquisition服务读取的是已保留采集，不是290次新拍照。

- 前290次：NO_DECISION_RELEVANT_VIEW_GAP:NO_LOCALIZED_MISSING_MEASUREMENT。
- 后16次：OWNED_UNRESOLVED_CONTACT_UNAVAILABLE。
- 290条assessment均missing_depth_pixels=0、outside_image_pixels=0、excluded_region_pixels=0。未证明存在可由新视角补齐的局部缺测。
- 当前消息列表被穷尽后退出；运动额度4没有消耗，recovery时间预算还剩1139.441493 s。最终 `current.result()`重新抛出原始SEARCH_INCOMPLETE，而不是中间恢复拒绝名。

| recovery计时窗口 | 区间并集秒 |
|---|---:|
| 306个driver action goal→result | 53.332762 |
| 嵌套owner prepare request→response | 37.155675 |
| 290个嵌套retained acquisition request→response | 30.298553 |
| 上述全部区间并集 | 53.332762 |

恢复窗口未被action区间覆盖的7.234225 s不能自动叫做idle。纯assessment没有独立timer；37.155675减30.298553的差包含current检查、反序列化、assessment、记录和其他工作，不能都归给assessment。因此memoization是否值得做不能靠猜测；已直接测得重复证据传输/取回至少占上述30.298553 s嵌套区间。

`supplement.json`保存全部306个query和placement，按20个物理probe签名分组。每组query数与不同物理placement pose数如下；它们都是同一接触几何针对不同放置目标的重复。

| 组 | query数 | 不同placement pose数 | 已完成assessment的query数 | 接触centre UV | yaw rad |
|---|---:|---:|---:|---|---:|
| 1 | 45 | 45 | 43 | [0.6475, 0.38749999999999996] | 1.617858331 |
| 2 | 45 | 45 | 43 | [0.6475, 0.38749999999999996] | -1.523734322 |
| 3 | 16 | 16 | 16 | [0.48250000000000004, 0.7725] | -1.523736310 |
| 4 | 16 | 16 | 16 | [0.48250000000000004, 0.7725] | 1.617856343 |
| 5 | 21 | 21 | 18 | [0.48750000000000004, 0.7725] | -1.523736310 |
| 6 | 21 | 21 | 18 | [0.48750000000000004, 0.7725] | 1.617856343 |
| 7 | 24 | 24 | 24 | [0.49250000000000005, 0.7725] | -1.523736310 |
| 8 | 24 | 24 | 24 | [0.49250000000000005, 0.7725] | 1.617856343 |
| 9 | 30 | 30 | 30 | [0.6425000000000001, 0.38749999999999996] | 1.617858331 |
| 10 | 30 | 30 | 30 | [0.6425000000000001, 0.38749999999999996] | -1.523734322 |
| 11 | 9 | 9 | 9 | [0.49750000000000005, 0.7725] | -1.523736310 |
| 12 | 9 | 9 | 9 | [0.49750000000000005, 0.7725] | 1.617856343 |
| 13 | 1 | 1 | 1 | [0.5025000000000001, 0.7725] | -1.523736310 |
| 14 | 1 | 1 | 1 | [0.5025000000000001, 0.7725] | 1.617856343 |
| 15 | 4 | 4 | 4 | [0.49250000000000005, 0.7775] | -1.523736310 |
| 16 | 4 | 4 | 4 | [0.49250000000000005, 0.7775] | 1.617856343 |
| 17 | 2 | 2 | 0 | [0.5325, 0.3825] | -1.523736310 |
| 18 | 2 | 2 | 0 | [0.5325, 0.3825] | 1.617856343 |
| 19 | 1 | 1 | 0 | [0.47750000000000004, 0.5325] | -3.094534188 |
| 20 | 1 | 1 | 0 | [0.47750000000000004, 0.5325] | 0.047058466 |

290条有效assessment仅覆盖前16个物理签名。最后4组（2、2、1、1个query）均因context不可用而没有assessment，缺测状态为not_evaluated；其余10个context拒绝query属于已在更早有效检查过的签名。不能将306个query全部称为“已证明无缺测”。

`pickup_observation.py::assess_pickup_observation`只消费domain、接触模型、物理probe和采集；placement验证发生在 `view_owner.py` 的assessment通过之后。因此不能合并整个恢复action或跳过不同placement的admission/native验证。

290次acquisition响应具有68种原始CDR SHA。68种全部反序列化后完整Response字段一致，evidence_sha256唯一为 `58fd3b483fa3ad46ce22351aa7b25701fa684e2a6af665a930b2212d7c654161`；depth、mask、RGB各自data SHA均唯一。原始CDR字节不相同，字节差异原因未确立。本次对“同证据”的判断以完整字段比较及明确evidence identity支持，而不是只比较domain或时间戳。

context retained边界至首个UNAVAILABLE action为 60.169350 s；源码context默认寿命60 s，lookup会过期清理且相同remember不会续期；306个query均在已保留的context名单中。这与expiry路径一致，但没有单独的expiry事件/内部状态dump，故将准确淘汰原因标为源码和时间支持的解释。此次不建议为这16次尾部单独增加防御逻辑。

## 源码机制与最小修复建议（未实施）

生产者 `unresolved_probe`统计接触domain网格上的未证明支撑；这不等同于相机像素缺失。`preparation.py`把它们全部放入SEARCH_INCOMPLETE响应。消费者 `PickupPreparationAttempt.observation_probes`只按身份、query非空和unproven_cell_count>0筛选，尚未做像素级缺测判断。`PickupPreparationRecovery.run`按(domain,query)去重；每次失败无条件continue，次数仅由真正dispatched motion累加，所以306个零运动拒绝仍会被依次调用。这是有限、可复算的无进展枚举，不能称无限循环。

建议修复边界是**恢复动作之前的缺测资格筛选和既有证据读取**，不放宽安全、TTL、规划或预算。一个最小的行为目标：owner在一个有界、仍有效的观测上下文中只取回一次精确冻结采集，对完整证据身份+物理probe批量做纯assessment，将真正CONDITIONAL_OBSERVATION_NEED的query交给恢复队列；原始unresolved诊断仍完整留档。这样不必为明知无缺测的query逐次建立action。具体接口/保留策略须由实现者结合现有owner契约确定，不应直接按contact位置缓存整action，也不能遇到首个无缺测就停止整个domain。

若选择复用负assessment，key必须绑定完整采集/原始证据身份、domain、contact model、centre/yaw/footprint和unproven count，并服从当前保留/撤销/截止。只缓存纯NO_LOCALIZED_MISSING_MEASUREMENT判断；positive分支仍需每个placement分别验证。新采集、同domain下不同原始证据、模型/接触几何变化都不能复用旧判断。仅同domain不构成复用授权。

必要行为控制建议：

1. 归档有效覆盖的290-query/16-signature负例：保留原SEARCH_INCOMPLETE和完整诊断，0运动、0新观察；一个有界批次最多读取1份原始采集、每个精确物理签名最多1次纯assessment，恢复action不应被这些已证实的负query触发。另4个未评价签名必须另行assessment，不能继承全负结论。此为拟议行为验收，不是已测提速。
2. 前部负例、末尾真实缺深度/出画例：后者仍可触发正常恢复；不能全域early-stop。没有缺测但domain支撑未证明时保持“不知道”，不填补支撑。
3. 同接触、不同placement的positive例：独立执行原placement admission/scene/native检查；一个不可达目标不能阻断另一个目标。
4. 相同domain但view/depth/mask或模型/接触几何变化：旧负结果失效；撤销、过期、deadline不能因批处理或缓存续期。
5. 实际新视角成功后：必须重新观察、同箱关联、重新准备；新采集替换旧队列。retain读取不计作新观察。

未测纯assessment运行成本或修复后的行为，故不承诺memoization或批处理的速度/容量收益。准备端117次release碰撞、267.990 s非native尾段和恢复阶段资格筛选是不同问题，应保持各自证据和测试边界。

## 复算

主脚本 `analyze_terminal.py`；关系与采集对比脚本 `supplement_analysis.py`；来源和消息对象在capture.json、sources/、payloads.zip。仅做离线反序列化，不创建节点。执行需要冻结安装的消息库。

```bash
bash docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed1_terminal/reproduce.sh check
```

后缀必须尚未使用。每次分析独立保存attempt、输入SHA和失败栈；不覆盖失败。`write_report.py`从JSON生成本报告。`missing_rpc.json`及missing_rpc/保留唯一无response调用的原始请求与terminal。manifest与verification记录最终文件校验及复算一致性。正式角色注记草稿由父代理整合，未提交git。
