# 函数调用、接口保留与统一几何迁移计划

- status: planned_not_dispatched
- author: codex
- model: gpt-6-astra
- reviewed_base: 632a794cb9fefc0d832da5964c5f348f5caeae60
- scope: O + Depth；装箱整链、隔离抓取/调试与兼容接口迁移
- implementation: 未开始；本文件记录已确认边界和执行设计

## 1. 用户已确认的决策

1. 装箱唯一生产主链为 `PrepareJointOperationV2 → ExecuteJointOperationV2`；保留明确隔离的只抓取/调试能力。
2. 保留 `hardware_pick_driver.py` 的独立抓取能力：检测、候选抓取、吸附重试、DI0确认、抓后保持、明确释放。其抓后分段装箱分支迁移并验证后退役。独立抓取后不能自动接入一份新完整pick-place计划。
3. 保留 `ComputePlacementV2`、`SelectPlacePathV2`、`BuildMotionSequenceV2`、`ProbeMotionSegmentV2` 的独立规划/诊断能力，统一复用核心与数据契约，不长期维护另一套装箱策略。
4. v1行为接口逐步退役；迁移期间仅由显式兼容入口启用。已固定拒绝的Build/Select在清除客户端及readiness依赖后删除。不长期维护双版本。
5. `AttachmentGeometry` 为统一几何来源。每个具体抓取候选的保守包络及完整位姿用于placement空间准入、开口、局部与整链碰撞；绑定的实测箱体用于物理支撑、吸盘覆盖、观测匹配。改变抓取关系须重新绑定和复核，消费者不自行膨胀。本任务不改变膨胀数值。
6. 用户确认没有已知仓库外旧v1调用方；无需继续等待不存在的外部名单。删除前仍完成仓库、启动与实际运行记录核查；发现外部调用时列出具体证据再讨论。

G冻结；Livox-only/混合输入暂停；cuRobo、Atlas收益验收、深度/高度Policy算法调整不纳入本次迁移。用户关于单个测试位姿只测一次的要求继续适用。

## 2. 复核后的现状（不是目标架构）

|路线|实际调用|当前缺口|
|---|---|---|
|硬件独立抓取|driver.run → PickSession.run_request → build_candidate_pick_segments → ports.probe/execute_segment → v1或typed V2服务|`_build`旧客户端用于readiness；没有查到调用`TypedDriverAdapter.build_pick()`。开启frame_runtime不等于已调用V2 build|
|分段抓后放置|HardwarePlacePlanner.plan → adapter.compute_placement → ComputePlacementV2 → nominal_placement_response → SelectPlacePathV2|实际抓后再规划，不能保证抓前整链；将退出装箱生产路径|
|三箱整链|PrepareJointOperationV2 → _placements/enumerate_placements/placement_query → contacts → candidate_for_contact/freeze_geometry → planner/endpoints/aperture/connection → certification → retained plan → ExecuteJointOperationV2|初始placement准入用检测尺寸；预估包络只作排序提示，与实际抓取包络尚未统一|
|默认启动|裸sim_world默认legacy_segments；硬件pick默认frame_runtime=false；整链profile显式joint_operation|入口不同，不能将某一profile通过算作所有入口通过|

旧BuildMotionSequence/SelectPlacePath服务已是拒绝端点。PlanMotion/Vacuum/Probe等旧端点仍有行为。`authorize_legacy_effect()`只验证ready，不是v1禁用开关。Shared process、import、创建client、等待service和实际RPC调用必须分别记录。

## 3. 目标调用结构

```mermaid
flowchart TD
  A[生产装箱入口] --> P[PrepareJointOperationV2]
  P --> O[统一地图快照与观测绑定]
  O --> C[抓取与放置候选共同求解]
  C --> G[AttachmentGeometry + 候选位姿]
  G --> S[统一placement准入与支撑判断]
  S --> L[共享局部分支 / 开口连接 / 完整认证]
  L --> R[保留完整计划与事件屏障]
  R --> E[ExecuteJointOperationV2]
  E --> M[唯一运动owner / 吸附边界 / 地图复核]
  D[隔离的抓取与调试入口] --> F[独立规划适配器]
  V[V2独立规划诊断服务] --> F
  F --> G
  F --> L
  D --> X[显式独立动作执行]
  X --> M
```

图中共享能力是窄函数/port，不是让所有服务反向调用prepare节点。packing内核保持ROS-free；不得新增packing→planning→packing循环依赖。Attachment层创建冻结几何，packing消费只读几何视图和明示frame，不再次构建误差包络。

生产主链失败不静默回落分段装箱。独立服务的plan-only结果不授予装箱执行权。独立抓取/调试的动作通过统一motion ownership及明确授权，可保留typed V2单段传输；不因此保留第二套装箱编排。

## 4. 保留、迁移、退役清单

|对象|目标处置|必须保留/统一的内容|
|---|---|---|
|PrepareJointOperationV2 / ExecuteJointOperationV2|生产主入口|整链identity、start q、实际G、模型/地图、legs、barriers、证书、执行复核|
|hardware_pick_driver / PickSession|保留独立工具，迁移内部调用|重试、DI0、保持、显式释放；移除分段装箱及无效旧readiness依赖|
|ComputePlacementV2|保留独立空间规划适配|具体G绑定的Geometry、地图来源、名义目标和包络位姿；不能只靠裸box_wdh约定|
|SelectPlacePathV2|保留独立路线规划适配|调用共享连接/开口/认证；禁止维护另一套候选策略或执行编排|
|BuildMotionSequenceV2|保留抓取局部规划适配|保留选中吸附点和实际接触关系；共用局部规划/时间参数化；返回可验证的规划结果|
|ProbeMotionSegmentV2|保留诊断|同一模型/场景/几何，明确局部范围与无执行权|
|PlanMotionV2|独立工具的执行传输，受共同owner约束|不得在装箱整链内部隐式重规划另一条轨迹；不得绕过证书/attachment状态|
|VacuumCommandV2|保留共同吸附执行边界|物理结果、实测attachment、预测比对、失败状态；禁止仅改bool即宣称有载荷|
|旧BuildMotionSequence / SelectPlacePath|优先退役|先移除客户端、ready检查、构建安装与文档引用，再删IDL/注册/拒绝代码|
|旧ComputePlacement / PlanMotion / Probe / Vacuum / GoToRobotPose等行为端点|分批迁移后退役|先替换实际调用与独立工具行为，再关兼容注册；不得仅删除名字|
|DetectLuggage、SyncStaticScene、CheckGraspLocalPaths等无V2后缀共享服务|保留职责|按实测用途和契约判断，不按名字判定旧接口|
|PreparePlacementPriorV2|保留有明确用途的只读候选诊断|不生成执行权；实际计算逐步调用共同geometry/map/core，不与整链争做owner|
|地图lease/token/查询服务|保留当前O及冻结G接口|共同snapshot port；保持原生分辨率、unknown、content/version/epoch/validity/时间来源|
|仿真spawn/finalize、评测工具|保持fixture隔离|只服务仿真物理管理，不将GT几何注入生产候选|

不为了统一命名引入一套V3。若现有V2 wire不能表达必需几何，按同一迁移批次更新IDL和所有受影响客户端，并重建产物；旧wire不能解释为缺省“名义尺寸”。最终字段明细、弃用字段和冲突规则必须在实现前单列schema diff供复核。

## 5. 统一输入输出的硬约定

- Geometry：`measured_dimensions_wdh`、名义box↔tool关系、conservative尺寸及tool↔envelope关系、limits、digest。抓取前实际候选尚未形成时允许提案，但不能标为已完成的placement准入或交给执行。
- Placement：输出名义最终箱体位姿及对应包络位姿/geometry digest，明确settled/release/entry三个阶段。包络中心不能当作名义箱体中心；顶面与支撑按实测几何计算。
- 搜索：对具体G的包络进行位置生成/硬准入后才进入最终候选保留。可以用便宜的宽松候选生成减少计算，但不能先按名义几何截成8个，再称完成了包络候选搜索。不得用中心抓取包络硬排除可能由合法偏心抓取实现的位置。
- 地图：同一个snapshot/source贯穿准入和碰撞；配置、epoch、content、validity、观测时间、初始化来源和原生分辨率不丢失。重复观测与内容变化按已确认规则区分。查询局部区域时返回明确coverage，不能把未读区域当作空闲。
- 场景：ULD完整模型、已有箱、O障碍与本箱身份各有明确来源；保留原不确定参数和O扩展参数及单次应用的证明，不能重复扩大。
- 支撑接触：支撑规则与碰撞规则分别命名；不可将包络扩大后的底面积当真实支撑，不可通过泛化碰撞豁免解决包络与floor/support冲突。出现冲突应保留案例并讨论适用阶段，不自行缩小包络。
- 规划/执行：已认证轨迹和实际发送轨迹绑定；取消、异常、抓取关系变化及地图变化经过同一生命周期，不因更换接口忽略终点检查。
- 观测不足、IK失败、预算结束和接口失配分别返回已有证据支持的原因。普通搜索失败不得自动触发额外传感器动作或旧流程回落。

## 6. 实施顺序与阶段交付

### S0：冻结调用清单与可运行基线

将现有review整理成结构化`call_routes.json`和差异表，每条边记录profile、caller/function/line、service/type、handler、被调核心、条件、effect和证据级别（definition/registration/readiness/call/runtime）。特别标注hardware build的ready-only引用。保存source/install/IDL/model/config哈希、import路径与所有related dirty diff。

验收：主入口、独立抓取、四个保留V2规划服务、吸附、地图、native及待退役v1全部有记录；不能用仅import的边补成实际调用。针对各profile做不运动的启动/客户端预演，1次实际准备完成的样本；缺环境/输入记not_evaluated，不能算通过。

### S1：共享契约与函数边界设计

基于现有AttachmentGeometry、OperationMapSource、Snapshot、PoseContract和OperationCandidate设计只读输入输出；保留窄的geometry/placement/endpoint/connection/certification/effect模块。先更新最邻近架构契约，再实施。列出每个V2的逐字段迁移方案，尤其ComputePlacementV2的Geometry和MapSource缺口。无frame qualifier的坐标或把absolute ceiling放入size字段均不允许。

交付复核点A：字段diff、每项能力唯一核心函数、依赖方向和退役迁移表。若需改变已确认的用户功能、策略或数据来源，先提问；单纯模块命名由实现者决定。

### S2：优先对齐O整链placement与碰撞几何

覆盖默认枚举、显式slots、floor/stack任务过滤、重规划/refresh和settled admission。将具体候选Geometry一路绑定到placement、endpoint、opening和scene。`rank_payload_clearance`只给排序信息，硬准入单独表达；保留走廊排序而非固定直线运动硬门的用户决定。将名义pose/包络pose和空间拒绝原因在边界可观察化。

验收采用第7节矩阵。新旧候选集合因修复硬准入发生变化应逐项解释，不能要求与旧错误候选字节相同；也不允许顺带改变深度排序、保留数量或运动预算。

### S3：V2独立能力与抓取工具迁移

四个V2独立服务改为共享核心的薄适配；本地pick waypoint生成只作为几何提案，最终运动由共同局部规划/认证得到。driver保留候选ID、重试和DI0语义，不能适配器重新选rank最高项导致丢失当前候选。独立工具不装配第二条装箱链。保留PlanMotionV2/VacuumCommandV2作为明确的工具动作传输和共同effect边界。

验收：模拟端口/ROS请求行为证明同输入落入相同核心且结果身份一致；只读接口不调用控制器/真空；抓取失败、重试成功、DI0未确认、保持和显式释放各1个案例，副作用顺序符合原意图。整链活跃时独立工具不能取得第二个motion owner。

### S4：入口收敛与v1退役

先提供明确生产profile和独立工具profile，记录resolved pipeline；移除hardware driver分段装箱。逐一迁移v1实际调用，移除ready-only引用，最后删除拒绝端点与无人使用的v1 schema/注册/安装项。已有冻结G所需v1接口不在本轮强删；登记冻结依赖并从O生产组合排除，留到G解冻迁移。显式兼容profile只在尚有迁移对象时存在，结束后移除。

验收：生产启动不注册兼容动作端点、不启动legacy selector/waypoint owner；共享native和独立服务按明确composition启动，不相互重复ownership。旧fixture/import不能使构建假通过而运行仍命中旧路径。错误profile混用在动作前被检测，报告具体配置，不默默选择另一版本。

### S5：安装产物与完整模型集成

干净build/install前缀重建所有变更IDL及消费者，以真实import/可执行文件/类型支持哈希确认运行产物。Gazebo完整模型、O 2cm、Depth、当前scene和原不确定配置；运行一次三箱自主放置，不强制第三箱叠放。记录实际layer和容量结果，未出现叠放则叠放覆盖not_evaluated，不能伪称通过。用真实观测输入，GT只用于独立评测。

成功标准：三箱各返回COMPLETE、motion_terminal=true、无残留attachment；prepare/execute引用同一保留计划，地图刷新/释放/退出证据完整；禁止的物理碰撞或穿透样本数0。包络覆盖评估单独报告，不能将功能成功当作覆盖合格或实机资格。若原有已知执行/控制问题阻断，报告实际阶段，不为接口迁移调阈值，也不宣称集成完成。

先做startup rehearsal；尚未进入第一个任务的启动故障不消耗产品样本。单个案例一次，不以多次偶然成功替换首个失败。硬件迁移先做安装和无动作入口验证；实机运行需要实测ULD输入和后续明确排程，本计划不自动发送实机动作。

## 7. 行为验收矩阵与判据

|编号|固定输入/工作量|可计算判据|
|---|---|---|
|G1|中心/偏心抓取 × 平行/实测微倾角 × 0/90/180/270四方向，共16组合；尺寸和G从冻结fixture清单读取，数值在运行前存盘|所有边界同一geometry digest；完整变换后顶点差≤1e-9m；序列化还原digest完全相同；不得再次放大|
|G2|上述16组合 × 默认/显式slot/floor/stack/refresh/settled复核6入口，共96比较单元|相同阶段/相同目标的空间碰撞准入结论一致；任务floor/stack仅改变候选适用层，不改变该目标的几何。每个结论记录input digest；无适用目标的组合单独not_applicable并解释|
|G3|4个有独立预期的合成几何例：名义可放但包络碰ULD；包络碰已占体素；包络与所有障碍分离；只有膨胀面积获得支撑|前三项空间准入依次拒绝/拒绝/通过；第四项物理支撑必须拒绝。合成测量fixture仅测试，不能输入在线生产作为事实|
|G4|最近诊断的60个深处请求+3个成功对照，各1次；无效diagnosis02排除|每案例有新旧准入/局部阶段/geometry diff；原碰撞案例不得因丢障碍、缩包络或frame错误假通过。IK失败不能改名为几何不可达。新有效候选需独立记录，不偷换旧输入|
|R1|生产整链、独立抓取、独立规划诊断、迁移期兼容4组合及错误混用1例|入口receipt与实际调用一致；生产无v1/分段fallback；错误混用0动作；无两motion owner并发|
|R2|四个保留V2服务各1个合法请求+1个不一致geometry/map身份请求，共8例|合法调用实际核心；非法请求在副作用前拒绝；独立plan/probe总控制器/真空调用次数0|
|R3|抓取失败、候选重试成功、DI0未确认、抓后保持、显式释放5例|不丢candidate_id；未确认不报告attached；保持不自动释放；显式释放只执行一次；未调用placement装箱分支|
|M1|地图内容不变的新观测、内容改变、epoch改变、未读取区域4例|分别保留可用计划证据时间/重新认证/撤销旧身份/unknown不视为空闲|
|I1|正确安装、旧IDL、错误import前缀、旧模块4例|正确1例通过；其余3例被行为检查识别，错误产物0运动；记录实际module路径及schema/model/hash|
|E1|完整Gazebo自主三箱1次|见S5，三箱逐箱判定；不以2/3或重跑覆盖失败报告|

上述G/R/M/I是确定性契约测试，要求全部适用比较通过、0错误接纳；不估计随机规划成功率。E1是一次三任务功能验收，编码的是本次任务均完成，不足以证明生产单箱可靠性或长期吞吐；不设未经测量的统计成功率门槛。没有发生的故障路径不声称已覆盖。

现有针对性测试起点（需补充上表行为，不以源码文本搜索代替）：

```bash
scripts/production/run.sh /usr/bin/python3 -m pytest -q \
  src/luggage_planning/test/test_attachment_geometry_transport.py \
  src/luggage_planning/test/test_joint_operation_endpoints.py \
  src/luggage_planning/test/test_joint_operation_scenes.py \
  src/luggage_planning/test/test_typed_candidate_pick.py \
  src/luggage_planning/test/test_production_install.py \
  src/luggage_packing/test/test_placement_query_consumers.py \
  src/luggage_gazebo/test/test_operation_launch.py
```

测试前先用build receipt准备同一production环境；不得混用Conda Python和ROS Humble Python。S0冻结fixture清单后，S1必须给每个新增测试确定命令/参数与expected结果，再提交实现；当前没有声称这些未来新增case已存在。live集成使用`scripts/production/simulation.py --start --three-box --occupancy-backend observer --observation-sources rgbd`，其evidence/semantic-deps/build-receipt/profile参数必须从S0/S5实际冻结记录填入，而非猜路径。

## 8. 证据与测试过程

所有结果置于`docs/status/evidence/call_route_consolidation/<run>/`，不覆盖历史deep_placement。每轮先记录revision、dirty diff、inputs、命令、预算、时间、artifact hash与teardown。诊断日志和正式耗时分开；不承诺本任务达到15Hz或更快规划。

|边界|T1|触发T2/T3|保存与重放|
|---|---|---|---|
|入口/安装|profile、resolved handler、import/type路径|错误前缀/类型/混用|完整receipt、IDL/model/config hash、错误响应；重跑相同无动作入口|
|placement/Geometry|候选、G、nominal/envelope pose/digest、map source、阶段判据|准入差异、拒绝原因不明|无损请求响应、快照引用及所需页面、变换、包络顶点；离线调用同一核心|
|native/认证|branch、seed、phase、reason、timing、scene digest|IK/碰撞/预算/认证失败|准确scene CDR、请求/响应、失败状态/物体对/关节，必要时单案例T3；原请求native replay|
|执行/观测|plan/leg/barrier/attachment/map身份、动作状态|终点/吸附/地图刷新/碰撞异常|实际发送轨迹、反馈、DI0、物理contact评测及原始观测窗口，GT分开；仅离线评测，不重放实机动作|

每个RPC保留完整调用起止及对应输入输出，不裁掉长规划请求。需要连续传感器窗口时，rehearsal先测相关阶段延迟P95及传感周期，pre/post各取max(2×P95,2×周期)，将计算结果写manifest再运行；不能预设未确认可用的传感信号。独立局部case默认32MiB预算、离线campaign 4GiB；live按每箱10GiB、整轮32GiB上限，CDR/点云无损压缩与按hash去重。预算不足先暂停新样本、调整捕获方案，不截断关键证据。manifest必须列capture_complete/replay_possible/missing_items。

所有失败先flush、hash核对再退出/重跑；T3只针对未解释的case。Gazebo遵守单栈独占与scripts/stop_sim.sh，不因不同ROS_DOMAIN_ID并行开世界。缺关键证据即incomplete，不计为通过。

## 9. 复核与收尾

- 复核A：S1接口字段和核心边界；只有超出已确认保留能力/数据规则的决策再提问。
- 复核B：S2原63个案例变化表，确认拒绝来自相同几何而非放宽规则；之后进入独立工具迁移。
- 复核C：S4删除清单与实际调用记录；用户已确认无已知外部客户端，无需重复询问同一事实。
- 最终报告：已迁移/保留/退役列表、函数调用图、源码与install证据、逐项测试与未完成项、回退方式。回退是显式选择已验证revision/profile，不是运行中自动切回旧算法。
- 每阶段实现按职责独立commit；不混入共享工作区其他修改。正式派发前，将本计划提交形成不可变plan_revision，建立带owner/generation/base_revision的runnable任务并按agent_start/complete执行。本轮只完成计划，不创建伪造plan_revision或宣称实现已派发。

## 10. 依据

- `docs/agents/reviews/2026-11-16_1400_call-route-retention-discussion.md`（用户决策记录）
- `docs/agents/reviews/2026-11-16_1230_legacy-interface-review.md`（90个接口字段清单，含后续更正）
- `docs/agents/reviews/2026-11-16_1300_hardware-build-v2-call-review.md`（真实hardware build调用纠正）
- `docs/agents/reviews/2026-11-16_1200_envelope-consumer-audit.md`
- `docs/status/evidence/deep_placement/20261116/REPORT.md`
- `docs/architecture/production_orchestration.md`
- `docs/architecture/placement.md`
- `docs/architecture/placement_prior.md`
- `src/luggage_planning/README.md`
