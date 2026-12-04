# 2026-11-16 -- 旧接口与新整链契约完整静态 Review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

**后续调用链更正**：见 `2026-11-16_1300_hardware-build-v2-call-review.md`。hardware_pick_driver的v1 build客户端实际是readiness依赖，当前抓取通过PickSession本地生成segments，没有查到调用TypedDriverAdapter.build_pick。本文关于其默认必然停在v1 build调用、typed driver自动调用BuildMotionSequenceV2的推断被后续复核取代；端点/schema描述不变。

本轮只生成review报告，未修改源码、配置、接口或运行产物，未启动仿真。基线HEAD为632a794cb9fefc0d832da5964c5f348f5caeae60；工作区包含既有并行修改和本轮之前的局部诊断计数，不代表该提交的纯净构建。结论依据当前源码、launch/profile、IDL和指定三箱历史证据；没有在线ROS图或实机流量抓取，不能宣称查清工作区之外部署的所有客户端。附录列出luggage_msgs全部Service/Action及O owner的Service/Action字段和非测试类型名引用，消息结构按主文重点审查。

核心结论：仍并存三种路线：旧v1兼容、typed v2分段路线、joint_operation整链。V2是契约版本，不等于整链。已有统一包络和地图抽象，但部分placement/复核入口未使用同一几何。旧v1 BuildMotionSequence和SelectPlacePath已是拒绝端点；其余旧端点有些仍具行为，不能一概当成废代码。不能把“服务已注册”“源码能调用”“历史执行过”混为一谈。

## 范围、证据等级与当前实际路线

- A（历史运行证据）：observer_rgbd_auto04实际三箱使用PrepareJointOperationV2、ExecuteJointOperationV2、DetectLuggage及整链native服务；地图为O+Depth。见runtime/prepare/boundaries.jsonl及原REPORT。不是当前硬件流量证据。
- B（源码可达）：launch启用时实例化节点/创建客户端，具体分支由参数和任务决定；没有本轮在线执行证明。
- C（兼容定义/工具）：IDL存在、测试或工具引用、或注册后明确拒绝；不等于可用业务链。
- G冻结、Livox相关优化暂停；仅审查现有语义，不启动它们验收。

|入口|当前选择|结论与证据|
|---|---|---|
|sim_world.launch.py裸默认|planning_pipeline=legacy_segments|B；不指定profile仍会走旧分段默认，不能以文件名推断整链|
|joint_operation.profile.yaml|joint_operation，observer，rgbd；use_packing/use_cargo_map/start_placement_prior/frame_runtime均false|A+B；独立整链composition自建地图及native，禁止并启legacy owner|
|hardware_pick.launch.py|frame_runtime默认false；启动hardware_pick_driver和分段服务|B；没有证据表明该硬件入口已改成整链生产默认|
|hardware_pick_driver.py|保留v1 BuildMotionSequence/PlanMotion客户端；frame_runtime开启时创建TypedDriverAdapter|B；v1 build服务已拒绝，旧默认组合可能停在构建阶段，需独立启动行为验证，不能称可用生产默认|
|TypedDriverAdapter + hardware_place_planning|BuildMotionSequenceV2→PlanMotionV2；ComputePlacementV2→SelectPlacePathV2；VacuumCommandV2|B；仍为分段方案，不具备单次整链plan绑定|
|motion_planner_node.py|总注册旧Action/Probe，另由enable_joint_operation启用整链runtime|B；共享进程不等于同一调度契约|
|place_prior_node.py|可选独立read-only sidecar|B；当前三箱profile关闭，不是整链prepare的同名替代|

整链实际路线：DetectLuggage → 保留/评估观测与定向吸附 → PrepareJointOperationV2（内部共享placement kernel，**不调用ComputePlacementV2服务**）→ native局部/开口连接/完整认证 → ExecuteJointOperationV2 → VacuumCommandV2、MoveIt ExecuteTrajectory、地图刷新与复核。整链仍有未带V2后缀的共享服务；这并不使它们成为旧分段路线。

## 旧接口输入输出、现状和建议

|接口/族|输入 → 输出|状态与新接口对照|建议|
|---|---|---|---|
|DetectLuggage|空请求 → DetectedLuggage[]、success/message|A；新整链仍用。DetectedLuggage含pose/header、尺寸、顶面/高度来源、suction候选，但本身不携带完整观测代次/保守包络|保留检测职责；由新观测契约绑定observation_id/generation/frame，不应让感知节点替代Attachment膨胀。后续可增可关联观测身份，暂不改名迁移|
|ComputePlacement v1|DetectedLuggage、SlotSpec[] placed、geometry_hash、max_candidates → SlotSpec候选、分数、原因|B；placement节点仍注册；缺原生epoch/内容身份、姿态契约、统一attachment。新V2改善frame和revision但仍只有box_wdh|不继续扩展v1；仅兼容适配/明确拒绝。先修当前整链几何源，再定义统一placement query|
|ComputePlacementV2|box_wdh、height_measured、typed placed+平铺尺寸、hash/revision → typed slot/candidates与resulting_revision|B；typed分段路径使用；conservative_geometry是Python适配器可选参数，不是该ROS请求字段|必须显式区分尺寸语义并绑定Geometry digest/pose；不靠调用方默契。包络候选中心转换回名义中心的adapter应成为共同边界；不直接删除|
|BuildMotionSequence v1|pick、place_slot、phase、suction_candidate_id → MotionSegment[]|C；handler固定拒绝PLANNING_ROUTE_REQUIRED，无有效motion输出|保留短期带迁移信息的拒绝端点；迁移已知客户端后再删。必须修入口与客户端组合，不能仅宣称兼容|
|BuildMotionSequenceV2|pick/typed pick_pose、slot/grasp、box_wdh、显式TF与identity → 双份legacy/typed segments、contact_pose、timings|B；分段pick路径；并非PrepareJointOperation|兼容层保留，停止作为新的生产入口。清理双份结果与重复姿态前先证实所有消费者；不向整链反向引入|
|SelectPlacePath v1|box、SlotSpec[]、start pose/q、map revision等 → carry segments、selection_id|C；固定拒绝PLANNING_ROUTE_REQUIRED|无需补齐旧几何算法，迁移客户端并退役端点|
|SelectPlacePathV2|box_wdh、typed slot/surface/grasp、显式TF、box/generation、AttachmentGeometryV2 → path/hash/id、typed及legacy segments、timings|B；包络契约比ComputePlacementV2完整；仍在分段硬件路径|保留作为可审计兼容适配；明确其box_wdh是名义，碰撞geometry由唯一结构提供；不得再次膨胀|
|PlanMotion v1|无identity的MotionSegment → success/fraction/MoveIt码/settle|B；motion节点仍注册，可达legacy执行路径|不要作为新生产授权入口；显式兼容开关、客户端迁移和唯一motion ownership后退役|
|PlanMotionV2|typed segment与route/certificate/admission引用 →结果、诊断、admission耗时|B；改善分段准入，但单段仍不是完整pick-place计划|与整链执行分开标注；后续统一到绑定plan的执行入口，避免同一任务混用|
|GoToRobotPose action v1 / GoToRobotPoseV2 service|名称位姿等 →运动结果/认证信息|B；旧action与typed selector服务并存；新整链还直接用MoveGroup完成显式empty view|区分调试回零、空载观测与载荷任务，不自动替换为携箱接口；统一ownership与模型/场景来源|
|ProbeMotionSegment / V2|单段 →IK/fraction/result；V2多diagnostic|B；旧probe仍有实际计算handler，受ready gate，不是整链可行性证明|保留只读定位工具；结果必须标明局部、无执行权，不让其代替完整认证|
|VacuumCommand v1|enable →success/message|B；仍注册且有handler，缺box/代次/实测attachment|禁止新生产调用；迁移到V2。注意frame_runtime仅检查ready，不会天然拒绝所有v1效果|
|VacuumCommandV2|enable、request/scene/box/generation、measured_box、box_pose/grasp →实测抓取关系、attached_wdh、AttachmentGeometryV2、diagnostic|A+B；整链仍用。请求不直接携带预测包络；实际attachment在边界建立并由runtime比对|保留，审计预测/实测digest绑定、开关吸附副作用和失败恢复，不能仅因V2命名而认为与计划自动一致|
|Add/RemovePlacedBox v1|SlotSpec或旧标识 →success/message|B；G mapper旧服务仍注册；不是O整链观测更新|冻结不扩展；禁止把计划位置冒充观测。先统计实际外部客户端再移除|
|Add/RemovePlacedBoxV2|typed pose/size、测量来源、epoch/content/revision、operation/box/verify →新revision、状态/原因/身份|B；G/typed adapter有引用；比v1完善但“几何提交”不是原始点云融合|冻结保留；未来统一语义适配而非强行让O拥有G内部事务|
|ResetCargoMap / ResetCargoMapV2 / InitializeCargoEmpty|重置/声明空舱 →状态和身份（逐字段见附录）|B及整链map session；重置不等于实测或声明空舱|统一生命周期抽象，保持初始化来源；不能将老reset映射成默认空闲|
|GetCargoMapStats / Surface / Volume / Dense查询|不同revision/token/query →统计、表面或完整体积|B；stats/topic不能替代完整空间证据；GetCargoVolumeV2存在，不能说G无volume|统一snapshot port，保留原生分辨率、unknown、epoch/content/time；禁止静默surface-only回落|
|SyncStaticScene / AddSceneBoxV2 / RemoveSceneBoxV2|场景同步或typed几何 →结果|B；旧名称的静态同步仍可被新链利用；与placement数据库不同|保留单一静态模型authority；动态本箱身份必须可追踪，不能靠名字删除任意O障碍|
|SpawnNextBox / GetCurrentBox / FinalizeCurrentBox等|仿真fixture管理 →物理模型状态|A/B；只允许driver控制fixture；不是感知接口|保留仿真隔离；禁止spawn返回size/pose进入在线候选，不能要求实机提供它们|

### readiness不是版本隔离

`ros_frame_bindings/runtime.py:authorize_legacy_effect()`只执行require_ready并记录LEGACY_EFFECT_AUTHORIZED。不能声称frame_runtime=true会统一禁止v1。必须逐handler检查：BuildMotionSequence/SelectPlacePath自己明确拒绝；PlanMotion、Probe、Vacuum等存在其余逻辑。是否允许其动作还受motion ownership/具体业务检查，不能仅据端点存在推断能绕过所有保护。

## 新接口的数据是否更统一

|结构/接口|已有改善|仍存在的边界|
|---|---|---|
|PoseContractV2 + FrameIdentityV2|reference、orientation_semantics、frame/unit/stamp/scene/request|裸DetectedLuggage、旧MotionSegment和部分世界Pose仍需明确适配；不能同字段混用contact/TCP/box centre|
|AttachmentGeometry / AttachmentGeometryV2|实测尺寸+抓取关系+包络pose/尺寸+limits/digest；单次膨胀|ComputePlacementV2没有该字段，当前整链初始准入也没用完整包络；几何不能只传3个尺寸|
|JointOperationPlanV2|start_q、world_from_pick/place/settled、predicted_attachment、完整legs/barriers、model/map/observation/cert/plan digest|比独立段完整，但map_revision字段不是全部地图source身份；还依赖owner保留记录/check_prepared，不可只持有消息离线执行|
|OperationMapSourceV2|producer、epoch、content/config、validity、observed_revision、clock、初始化来源|独立旧Compute/Select并非都有相同source字段；surface identity与完整volume不能互换|
|PrepareJointOperationV2|显式start/observation/generation/model、候选与预算；返回绑定plan及trace|不是ComputePlacementV2的纯同签名替换；抓取前尚需共同求解grasp和place，不能盲目预设唯一包络|
|PreparePlacementPriorV2|read-only候选、snapshot/model、trace/cache|仅prior，不含整链执行权；template模式不能替代实测生产输入|
|ValidateRouteV2 / native snapshot services|精确场景和模型、逐腿认证/几何连接|共享低层能力应保留；无V2后缀的CheckGraspLocalPaths也不是旧分段执行API|
|StructuralPayload|明确包络空间硬门与名义顶面语义|flat/identity假设；当前整链未接入，存在不等于默认生效|

## 对齐缺陷与建议优先级

### P0：当前O整链placement与运动几何对齐

1. `_placements()`→`enumerate_placements()`初始硬准入用检测尺寸；actual candidate→endpoint/scenes用冻结包络。预估包络排序不等于同一几何准入。应规划共同的几何契约，明确抓取前提案、实际抓取关系与最终准入，保留nominal↔envelope完整位姿变换。
2. `observed_placement_slots()`、外部slots准入、`runtime_ports.settled_admission()`及refresh路径必须一起审查。不能只修默认枚举，让显式slot或任务模式继续旧尺寸。
3. 支撑、吸盘覆盖、观测匹配、实际顶面不能全部用膨胀尺寸；保守包络管理障碍/运输空间，真实箱面管理物理支撑，二者绑定同一结构。避免“增大支撑面积”或将包络中心误当箱体中心。
4. 统一source identity与原生resolution；O障碍扩展和payload uncertainty分别记录，不能消费者各自重复膨胀。现有60个局部诊断不证明所有碰撞由尺寸不一致独自造成。

### P1：生产入口与兼容边界

5. 明确唯一生产入口。当前裸sim/hardware默认与三箱profile不一致。建议先形成显式production profile和启动receipt，再迁移已知硬件driver，避免直接改裸默认破坏调试工具。本轮不实施。
6. 新业务只用完整prepare/execute；typed segmented保留单独compat profile，用同一Geometry、MapSource和模型输入。不得从新整链静默回落分段执行。
7. v1 build/select拒绝端点不重写算法。按consumer清单迁移/替换后退役；PlanMotion/Vacuum等仍有行为的旧端点先隔离、统计调用，再考虑删除。frame_runtime不能作为版本隔离的替代。
8. 统一诊断：每计划记录entry profile、实际handler、contract/schema、geometry digest、map source、model/config hash及fallback原因，解决“改A测B”。

### P2：接口简化和未来G对齐（G仍冻结）

9. ComputePlacementV2/SelectPlacePathV2/BuildMotionSequenceV2中裸尺寸、旧segments及显式TF重复字段，不立即破坏式删除。先设计必需字段、明确deprecated字段和矛盾拒绝规则，冻结客户端矩阵再迁移。
10. G/O维持共同port而非同一内部RPC；token/lease、内容版本、unknown/freshness需无损转换。仅参数切换/同点云类型不证明生命周期等价。G本轮不改。
11. 删除前必须有在线调用记录和外部客户端确认；本次静态零引用或只有测试不构成删除授权。

## 建议后续验证矩阵（尚未执行）

|验证|输入/环境|要求的可观察结果|
|---|---|---|
|入口选择|裸sim、joint_operation profile、hardware frame_runtime false/true；不执行运动|记录实际节点、端点、选定pipeline；整链不并启legacy owner|
|v1拒绝|旧build/select请求|明确PLANNING_ROUTE_REQUIRED，空轨迹且无控制调用|
|版本/ownership隔离|v1 PlanMotion/Vacuum与已授权整链冲突|记录唯一owner裁决，无第二任务运动或吸附副作用；不靠文本断言|
|几何一致|同冻结Geometry，默认/显式slot/floor/stack/刷新四入口|完整pose+尺寸+digest一致，包络不重复增长，名义中心转换可逆；碰撞硬门结果可解释|
|支撑语义|包络覆盖邻箱但名义底面无支撑的案例|不因包络扩大而创造物理支撑|
|地图更新|same content/new observation与changed content两例|前者按规则保留证据时间，后者完整复核；unknown不消失|
|构建对应|source/install消息和模块|记录IDL/模型/配置/模块路径及哈希，测试实际启动产物|

以上是建议实验，不是批准实现方案或已取得测试结果；次数、预算和正式阈值应在后续执行计划中冻结。

## Verification

审查当前launch/profile与关键handler，枚举IDL和非测试静态类型引用；查阅指定三箱证据。未启动节点、没有实时调用率样本、没有对兼容分支做行为验收。所有仍使用的判断限定到A/B/C，不以源码引用数宣称运行覆盖。外部未入库客户端和真实设备部署仍待在线审计。

## Pointers

- `src/luggage_planning/README.md`
- `docs/architecture/production_orchestration.md`
- `src/luggage_gazebo/launch/sim_world.launch.py`
- `src/luggage_gazebo/config/joint_operation.profile.yaml`
- `src/luggage_gazebo/luggage_gazebo/operation_launch.py`
- `src/luggage_planning/launch/hardware_pick.launch.py`
- `src/luggage_planning/scripts/hardware_pick_driver.py`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py`
- `src/luggage_planning/luggage_planning/deploy/hardware_place_planning.py`
- `src/luggage_planning/scripts/waypoint_generator_node.py`
- `src/luggage_planning/scripts/trajectory_selector_node.py`
- `src/luggage_planning/scripts/motion_planner_node.py`
- `src/luggage_planning/scripts/vacuum_controller_node.py`
- `src/luggage_description/luggage_description/ros_frame_bindings/runtime.py`
- `src/luggage_mapping/luggage_mapping/observer.py`
- `src/luggage_mapping/luggage_mapping/grid_g.py`
- `docs/status/evidence/policy_atlas_sensors/20261115/observer_rgbd_auto04/`
- `docs/agents/reviews/2026-11-16_1200_envelope-consumer-audit.md`

## 附录：全部自定义 Service / Action 的逐字段契约与源码引用

以下为静态类型名检索；引用可能仅是导入、辅助工具或旁路，不等于调用，更不等于已在运行。只列前6个非测试引用文件以限制篇幅；动态注册、外部客户端与设备SDK不在此检索的可证明范围。每个接口均列全部非注释字段，`---`依次分隔请求/结果/反馈。


### luggage_msgs/srv/AddPlacedBox

定义：`src/luggage_msgs/srv/AddPlacedBox.srv`；非测试静态引用文件数：5。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:55`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:4`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:9`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:52`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:8`

```text
SlotSpec slot
---
bool success
string message
```


### luggage_msgs/srv/AddPlacedBoxV2

定义：`src/luggage_msgs/srv/AddPlacedBoxV2.srv`；非测试静态引用文件数：5。

- `src/luggage_perception/luggage_perception/cargo_volume_mapper.py:33`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:50`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:441`
- `src/luggage_description/luggage_description/runtime_manifest.py:26`
- `src/luggage_description/luggage_description/runtime_graph.py:31`

```text
luggage_msgs/PoseContractV2 slot_pose
float64[3] size_wdh
string measured_source
uint64 expected_map_revision
string geometry_hash
float64[3] verified_center_container
float64 verify_tolerance_m
string operation_id
string expected_epoch
string expected_content_digest
string box_id
string verify_source
---
bool success
string message
uint64 resulting_map_revision
string status
string reason
string epoch
string content_digest
```


### luggage_msgs/srv/AddSceneBoxV2

定义：`src/luggage_msgs/srv/AddSceneBoxV2.srv`；非测试静态引用文件数：3。

- `src/luggage_planning/scripts/scene_manager_node.py:37`
- `src/luggage_description/luggage_description/runtime_manifest.py:25`
- `src/luggage_description/luggage_description/runtime_graph.py:27`

```text
luggage_msgs/PoseContractV2 slot
float64[3] size_wdh
string box_id
---
bool success
string message
luggage_msgs/BoundaryDiagnosticV2 diagnostic
```


### luggage_msgs/srv/BuildMotionSequence

定义：`src/luggage_msgs/srv/BuildMotionSequence.srv`；非测试静态引用文件数：7。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:9`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:51`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:44`
- `src/luggage_planning/luggage_planning/motion/planning_scene_client.py:10`
- `src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py:396`
- `src/luggage_planning/scripts/hardware_pick_driver.py:59`

```text
DetectedLuggage pick
SlotSpec place_slot
string phase
string suction_candidate_id
---
MotionSegment[] segments
bool success
string message
```


### luggage_msgs/srv/BuildMotionSequenceV2

定义：`src/luggage_msgs/srv/BuildMotionSequenceV2.srv`；非测试静态引用文件数：8。

- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:638`
- `src/luggage_gazebo/scripts/m3_three_box_driver.py:1011`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:322`
- `src/luggage_planning/luggage_planning/place/place_service.py:1`
- `src/luggage_planning/luggage_planning/place/waypoint_generator.py:200`
- `src/luggage_planning/scripts/waypoint_generator_node.py:47`

```text
string phase
luggage_msgs/DetectedLuggage pick
string suction_candidate_id
luggage_msgs/PoseContractV2 slot
luggage_msgs/PoseContractV2 grasp
float64[3] box_wdh
string container_source_frame
string container_target_frame
float64[3] container_translation
float64[4] container_quaternion_xyzw
int64 container_stamp_ns
bool container_stamp_is_null
string request_id
string scene_revision
luggage_msgs/PoseContractV2 pick_pose
---
luggage_msgs/MotionSegment[] segments
luggage_msgs/MotionSegmentV2[] motion_segments
bool success
string message
string reason_code
luggage_msgs/PoseContractV2 contact_pose
string stage_timings_json
```


### luggage_msgs/srv/CheckExecutionAdmission

定义：`src/luggage_msgs/srv/CheckExecutionAdmission.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/scripts/place_smoke_driver.py:45`
- `src/luggage_planning/scripts/trajectory_selector_node.py:112`
- `src/luggage_planning/scripts/motion_planner_node.py:709`

```text
string route_digest
string certification_id
uint64 admission_map_revision
string scene_revision
string leg_digest
string leg_load_state
---
bool live
string reason_code
string detail
```


### luggage_msgs/srv/CheckFrozenSuctionContactV2

定义：`src/luggage_msgs/srv/CheckFrozenSuctionContactV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/frozen_suction_service.py:180`
- `src/luggage_planning/luggage_planning/joint_operation/actual_contact.py:55`

```text
luggage_msgs/FrozenSuctionObservationV2 binding
string attachment_geometry_sha256
float64[3] measured_box_wdh
float64[16] box_from_contact_frame
float64 budget_s
---
bool checked
bool accepted
string reason
luggage_msgs/FrozenSuctionObservationV2 binding
string attachment_geometry_sha256
float64[16] world_from_contact_frame_at_observation
string quality_metrics_json
float64 plane_height_offset_m
float64 normal_difference_rad
string evidence_sha256
```


### luggage_msgs/srv/CheckGraspLocalPaths

定义：`src/luggage_msgs/srv/CheckGraspLocalPaths.srv`；非测试静态引用文件数：3。

- `src/luggage_planning/luggage_planning/placement_prior/local_paths.py:96`
- `src/luggage_planning/luggage_planning/joint_operation/endpoints.py:139`
- `src/luggage_planning/src/grasp_local_check_node.cpp:19`

```text
string request_id
string snapshot_id
string model_sha256
moveit_msgs/PlanningScene scene
geometry_msgs/Pose pick_box_world
geometry_msgs/Pose place_box_world
geometry_msgs/Pose box_from_tcp
geometry_msgs/Pose pick_approach_world
geometry_msgs/Pose pick_lift_world
geometry_msgs/Pose place_entry_world
geometry_msgs/Pose place_retreat_world
float64[3] box_wdh
luggage_msgs/PickupDepartureV2 pickup_departure
float64[] pick_entry_seed_joints_flat
float64[] place_entry_seed_joints_flat
float64 budget_s
---
string request_id
string snapshot_id
string model_sha256
bool complete
string reason
luggage_msgs/GraspLocalBranch[] pick_branches
luggage_msgs/GraspLocalBranch[] place_branches
string diagnostics_json
float64 elapsed_s
```


### luggage_msgs/srv/CheckPlacementToolV2

定义：`src/luggage_msgs/srv/CheckPlacementToolV2.srv`；非测试静态引用文件数：2。

- `src/luggage_planning/luggage_planning/placement_prior/collision_port.py:16`
- `src/luggage_planning/src/placement_tool_check_node.cpp:10`

```text
string request_id
string snapshot_id
string model_sha256
string frame_id
string tcp_link
string payload_id
moveit_msgs/PlanningScene scene
geometry_msgs/Pose[] tcp_poses
geometry_msgs/Pose[] box_poses
float64[3] box_wdh
float64 budget_s
---
string request_id
string snapshot_id
string model_sha256
bool complete
string reason
bool[] valid
luggage_msgs/RouteContact[] contacts
float64 service_time_s
```


### luggage_msgs/srv/CheckPreparedOperationV2

定义：`src/luggage_msgs/srv/CheckPreparedOperationV2.srv`；非测试静态引用文件数：2。

- `src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py:41`
- `src/luggage_planning/luggage_planning/joint_operation/prepare_node.py:19`

```text
luggage_msgs/JointOperationPlanV2 plan
---
bool current
string reason
luggage_msgs/FrozenSuctionObservationV2 frozen_observation
luggage_msgs/OperationMapSourceV2 map_source
```


### luggage_msgs/srv/CheckPreparedPickupViewV2

定义：`src/luggage_msgs/srv/CheckPreparedPickupViewV2.srv`；非测试静态引用文件数：2。

- `src/luggage_planning/luggage_planning/joint_operation/view_owner.py:51`
- `src/luggage_planning/luggage_planning/joint_operation/view_execution_ports.py:23`

```text
luggage_msgs/PickupViewPlanV2 plan
float64 budget_s
---
bool current
string reason
luggage_msgs/DetectedLuggage detection
luggage_msgs/SuctionTopDomainV2 top_domain
luggage_msgs/FrozenSuctionObservationV2 frozen_observation
luggage_msgs/SuctionSupportProbeV2 probe
uint8[] checked_scene_cdr
string baseline_scene_sha256
```


### luggage_msgs/srv/ClearCurrentBox

定义：`src/luggage_msgs/srv/ClearCurrentBox.srv`；非测试静态引用文件数：6。

- `src/luggage_gazebo/luggage_gazebo/eval_metrics.py:31`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py:56`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:12`
- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py:7`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:46`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:53`

```text
---
bool success
string message
```


### luggage_msgs/srv/ComputePlacement

定义：`src/luggage_msgs/srv/ComputePlacement.srv`；非测试静态引用文件数：12。

- `src/luggage_gazebo/launch/sim_world.launch.py:1441`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py:9`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py:983`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:69`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:1282`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:4`

```text
DetectedLuggage box
SlotSpec[] placed
string geometry_hash
int32 max_candidates
---
SlotSpec slot
bool success
string message
string geometry_hash
string reason_code
SlotSpec[] candidates
float64[] candidate_scores
string[] candidate_reasons
```


### luggage_msgs/srv/ComputePlacementV2

定义：`src/luggage_msgs/srv/ComputePlacementV2.srv`；非测试静态引用文件数：8。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:1165`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py:476`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:1373`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:67`
- `src/luggage_packing/scripts/placement_planner_node.py:103`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:441`

```text
float64[3] box_wdh
bool height_measured
luggage_msgs/PoseContractV2[] placed
float64[] placed_wdh_flat
string geometry_hash
uint64 expected_map_revision
uint32 max_candidates
---
bool success
string message
string reason_code
string geometry_hash
luggage_msgs/PoseContractV2 slot
luggage_msgs/PoseContractV2[] candidates
float64[] candidate_scores
string[] candidate_reasons
uint64 resulting_map_revision
```


### luggage_msgs/srv/DetectLuggage

定义：`src/luggage_msgs/srv/DetectLuggage.srv`；非测试静态引用文件数：20。

- `src/luggage_gazebo/luggage_gazebo/eval_metrics.py:12`
- `src/luggage_gazebo/luggage_gazebo/operation_pickup.py:14`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py:5`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:10`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py:34`
- `src/luggage_gazebo/scripts/scene_viz_node.py:2`

```text
---
DetectedLuggage[] luggage
bool success
string message
```


### luggage_msgs/srv/EnsureCycleStartV2

定义：`src/luggage_msgs/srv/EnsureCycleStartV2.srv`；非测试静态引用文件数：5。

- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:577`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:950`
- `src/luggage_planning/luggage_planning/routing/producer.py:66`
- `src/luggage_planning/scripts/trajectory_selector_node.py:141`
- `src/luggage_description/luggage_description/runtime_manifest.py:29`

```text
string scene_revision
---
uint8 ALREADY_READY=1
uint8 RECOVERY_REQUIRED=2
uint8 outcome
string reason_code
string zone
string attachment_state
string detail
```


### luggage_msgs/srv/EvaluateCargoViews

定义：`src/luggage_msgs/srv/EvaluateCargoViews.srv`；非测试静态引用文件数：0。

- 未检出类型名引用（不能据此直接删除）。

```text
geometry_msgs/Pose[] camera_poses
float64[] insertion_depths
geometry_msgs/Pose opening_pose
float64 corridor_radius
float64 max_range
bool evaluate_floor_coverage
bool publish_floor_coverage_debug
---
bool success
string message
float64[] expected_information_gain
int32[] visible_unknown_count
float64[] occlusion_ratio
float64[] corridor_free_confidence
float64[] floor_xy_coverage
float64[] floor_unknown_gain
float64[] inside_container_fov_ratio
```


### luggage_msgs/srv/EvaluateDirectedSuctionV2

定义：`src/luggage_msgs/srv/EvaluateDirectedSuctionV2.srv`；非测试静态引用文件数：3。

- `src/luggage_perception/luggage_perception/frozen_suction_service.py:109`
- `src/luggage_perception/scripts/luggage_detector_node.py:730`
- `src/luggage_planning/luggage_planning/joint_operation/contacts.py:50`

```text
string domain_sha256
luggage_msgs/DetectedLuggage detection
uint64 generation
string expected_quality_policy_sha256
luggage_msgs/DirectedSuctionQueryV2[<=8] queries
uint32 max_refinements
float64 budget_s
---
bool success
string reason
std_msgs/Header header
string domain_sha256
string quality_policy_sha256
string samples_sha256
luggage_msgs/DirectedSuctionContactV2[<=8] contacts
float64 elapsed_s
```


### luggage_msgs/srv/EvaluateFrozenSuctionV2

定义：`src/luggage_msgs/srv/EvaluateFrozenSuctionV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/frozen_suction_service.py:180`
- `src/luggage_planning/luggage_planning/joint_operation/contacts.py:175`

```text
luggage_msgs/FrozenSuctionObservationV2 binding
luggage_msgs/DetectedLuggage detection
luggage_msgs/DirectedSuctionQueryV2[<=8] queries
uint32 max_refinements
float64 budget_s
---
bool success
string reason
std_msgs/Header header
string domain_sha256
string quality_policy_sha256
string samples_sha256
luggage_msgs/DirectedSuctionContactV2[<=8] contacts
float64 elapsed_s
```


### luggage_msgs/srv/FinalizeCurrentBox

定义：`src/luggage_msgs/srv/FinalizeCurrentBox.srv`；非测试静态引用文件数：6。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:59`
- `src/luggage_gazebo/scripts/m3_three_box_driver.py:7`
- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py:7`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py:34`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:11`
- `src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py:494`

```text
---
bool success
string message
string model_name
```


### luggage_msgs/srv/GetCargoMapStats

定义：`src/luggage_msgs/srv/GetCargoMapStats.srv`；非测试静态引用文件数：11。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:60`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:1090`
- `src/luggage_gazebo/scripts/m3_three_box_driver.py:66`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py:247`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:69`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:1959`

```text
---
bool success
string message
float64 unknown_ratio
float64 occupancy_ratio
float64 occupied_volume
float64 free_volume
int32 unknown_count
int32 free_count
int32 occupied_count
int32 frontier_count
int32 total_voxels
int64 map_revision
string geometry_hash
int64 last_acquisition_stamp_ns
string map_source
int32 placed_count
bool cargo_observed
string epoch
string content_digest
bool occupancy_confirmed
string change_event
```


### luggage_msgs/srv/GetCargoMapSummaryV2

定义：`src/luggage_msgs/srv/GetCargoMapSummaryV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/cargo_map_query_service.py:62`
- `src/luggage_mapping/luggage_mapping/grid_g.py:34`

```text
luggage_msgs/CargoMapQueryRequestV2 query
string scene_revision
---
luggage_msgs/CargoMapQueryMetaV2 meta
bool occupancy_confirmed
string index_status
uint64 total_voxels
uint64 inactive_count
uint64 unknown_count
uint64 free_count
uint64 occupied_count
uint64 frontier_count
float64 unknown_ratio
float64 occupancy_ratio
float64 occupied_volume
float64 free_volume
int64[] semantic_labels
uint64[] semantic_counts
uint64 placed_count
int64 acquisition_stamp_ns
string map_source
bool cargo_observed
string change_event
luggage_msgs/OperationMapSourceV2 operation_source
```


### luggage_msgs/srv/GetCargoObservationV2

定义：`src/luggage_msgs/srv/GetCargoObservationV2.srv`；非测试静态引用文件数：1。

- `src/luggage_perception/scripts/cargo_observation_node.py:11`

```text
string request_id
uint64 acquisition_stamp_ns
---
bool valid
string reason
CargoObservationPartitionV2 observation
```


### luggage_msgs/srv/GetCargoSurfacePatchV2

定义：`src/luggage_msgs/srv/GetCargoSurfacePatchV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/cargo_map_query_service.py:66`
- `src/luggage_mapping/luggage_mapping/grid_g.py:34`

```text
uint8 FULL=0
uint8 PATCH=1
luggage_msgs/CargoMapQueryRequestV2 query
uint8 mode
luggage_msgs/CargoMapQueryIdentityV2 since_identity
---
luggage_msgs/CargoMapQueryMetaV2 meta
bool is_full
luggage_msgs/CargoMapQueryIdentityV2 since_identity
float64 floor_z_container
float64 ceiling_z_container
uint32[2] origin_index_xy
uint32[2] shape_xy
float64[] height
float64[] clearance
uint8[] state
float64[] known_ratio
uint8[] confidence
int64[] semantic_label
bool[] has_surface_z
float64[] surface_z_container
bool[] has_height_above_floor
float64[] height_above_floor
uint8[] contract_confidence
luggage_msgs/CargoMapSurfaceColumnV2[] patches
```


### luggage_msgs/srv/GetCargoValidity

定义：`src/luggage_msgs/srv/GetCargoValidity.srv`；非测试静态引用文件数：3。

- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:52`
- `src/luggage_packing/scripts/placement_planner_node.py:411`
- `src/luggage_mapping/luggage_mapping/session.py:16`

```text
---
string state                       # VALID|INVALID|BUILDING
string epoch                       # UUID string (lossless, verbatim)
uint64 generation
string reason
string reset_id
int64 transition_mono_ns           # monotonic-domain transition stamp
int64 transition_stamp_ns          # same transition in the store clock domain
uint64 map_revision
uint64 observed_revision
int64 last_integrated_stamp_ns
string geometry_hash
string config_digest
string clock_domain
string backend                     # "grid_g"
string events_json                 # latched transition log (bounded)
```


### luggage_msgs/srv/GetCargoVolumeV2

定义：`src/luggage_msgs/srv/GetCargoVolumeV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:53`
- `src/luggage_planning/scripts/place_prior_node.py:20`

```text
string scene_revision
string geometry_hash
uint64 expected_map_revision
string expected_epoch
string expected_content_digest
---
bool success
string reason
string scene_revision
string geometry_hash
uint64 map_revision
string epoch
string content_digest
string frame_id
uint64 acquisition_stamp_ns
string map_source
bool occupancy_confirmed
bool has_pending_changes
float64 resolution_m
float64[3] origin_container
uint32[3] dimensions_xyz
uint8[] states
bool[] active
```


### luggage_msgs/srv/GetCurrentBox

定义：`src/luggage_msgs/srv/GetCurrentBox.srv`；非测试静态引用文件数：14。

- `src/luggage_gazebo/luggage_gazebo/eval_metrics.py:12`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py:61`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:10`
- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py:8`
- `src/luggage_gazebo/scripts/scene_viz_node.py:26`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:48`

```text
---
DetectedLuggage box
bool success
string message
int32 generation
float64 mass_kg
string model_name
```


### luggage_msgs/srv/GetNextSlot

定义：`src/luggage_msgs/srv/GetNextSlot.srv`；非测试静态引用文件数：1。

- `src/luggage_packing/scripts/bin_packer_node.py:2`

```text
SlotSpec[] placed
---
SlotSpec slot
bool success
string message
```


### luggage_msgs/srv/GetPickupViewEvidenceV2

定义：`src/luggage_msgs/srv/GetPickupViewEvidenceV2.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/luggage_gazebo/selected_suction_capture.py:15`
- `src/luggage_perception/scripts/luggage_detector_node.py:744`
- `src/luggage_planning/luggage_planning/joint_operation/view_owner.py:51`

```text
string domain_sha256
luggage_msgs/DetectedLuggage detection
uint64 generation
luggage_msgs/FrozenSuctionObservationV2 binding
---
bool success
string reason
luggage_msgs/PickupViewEvidenceV2 view
```


### luggage_msgs/srv/GoToRobotPoseV2

定义：`src/luggage_msgs/srv/GoToRobotPoseV2.srv`；非测试静态引用文件数：7。

- `src/luggage_gazebo/launch/sim_world.launch.py:1184`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:584`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:573`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:1128`
- `src/luggage_planning/luggage_planning/routing/producer.py:62`
- `src/luggage_planning/scripts/trajectory_selector_node.py:131`

```text
string request_id
string pose_name
float64[] current_joint_state
string scene_revision
uint64 latest_map_revision
---
bool success
string reason_code
string detail
bool already_there
luggage_msgs/MotionSegmentV2[] motion_segments
string route_digest
string certification_id
uint64 admission_map_revision
string[] leg_digests
string[] leg_load_states
float64 certify_ms
```


### luggage_msgs/srv/InitializeCargoEmpty

定义：`src/luggage_msgs/srv/InitializeCargoEmpty.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/cargo_empty_service.py:8`
- `src/luggage_mapping/luggage_mapping/session.py:17`

```text
string initialization_id
string declared_by
string producer
string expected_epoch
string config_digest
string geometry_hash
---
bool accepted
bool replay
string reason
string epoch
uint64 map_revision
uint64 validity_generation
string initialization_id
string declared_by
int64 initialization_stamp_ns
```


### luggage_msgs/srv/InspectContainer

定义：`src/luggage_msgs/srv/InspectContainer.srv`；非测试静态引用文件数：0。

- 未检出类型名引用（不能据此直接删除）。

```text
string mode
---
bool success
string message
float64 free_volume
float64 occupancy_ratio
SlotSpec[] free_slots
```


### luggage_msgs/srv/IntegrateCargoView

定义：`src/luggage_msgs/srv/IntegrateCargoView.srv`；非测试静态引用文件数：4。

- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:7`
- `src/luggage_perception/luggage_perception/container_depth_observer.py:47`
- `src/luggage_perception/luggage_perception/cargo_view_integration.py:4`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:12`

```text
uint32 SCHEMA_VERSION=1
uint32 schema_version
string view_request_id
string candidate_id
builtin_interfaces/Time source_acquisition_stamp
int64 expected_map_revision
string geometry_hash
bool settled
int32 frame_count
string operation_id
string expected_epoch
string expected_content_digest
---
uint32 schema_version
bool success
string message
string reason_code
float64 unknown_ratio
float64 occupancy_ratio
int64 resulting_map_revision
builtin_interfaces/Time integrated_acquisition_stamp
string status
string epoch
string content_digest
```


### luggage_msgs/srv/NotifyOccupancyEvent

定义：`src/luggage_msgs/srv/NotifyOccupancyEvent.srv`；非测试静态引用文件数：2。

- `src/luggage_gazebo/scripts/place_smoke_driver.py:1867`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:55`

```text
string event
string box_id
float64[3] box_center_container
float64[3] box_size_wdh
float64 box_yaw
string source
---
string status
string reason
string epoch
string content_digest
bool occupancy_confirmed
```


### luggage_msgs/srv/OrchestratorStep

定义：`src/luggage_msgs/srv/OrchestratorStep.srv`；非测试静态引用文件数：0。

- 未检出类型名引用（不能据此直接删除）。

```text
string command
string target_state
string[] breakpoints
bool clear_breakpoints
string reason
---
bool success
string message
string paused_state
bool paused
int32 placed_count
string run_mode
bool probe_touched
string[] active_breakpoints
```


### luggage_msgs/srv/PlanObservationRouteV2

定义：`src/luggage_msgs/srv/PlanObservationRouteV2.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/luggage_gazebo/cargo_view_sequence.py:222`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:417`
- `src/luggage_planning/scripts/trajectory_selector_node.py:104`

```text
string request_id
string scene_revision
float64[] current_joint_state
geometry_msgs/Pose[] observation_targets
uint64 latest_map_revision
string purpose
---
bool success
string reason_code
string detail
luggage_msgs/MotionSegmentV2[] motion_segments
string route_digest
string certification_id
uint64 validated_map_revision
string[] leg_digests
string[] leg_load_states
float64 certify_ms
```


### luggage_msgs/srv/PlanSnapshotJointPathV2

定义：`src/luggage_msgs/srv/PlanSnapshotJointPathV2.srv`；非测试静态引用文件数：2。

- `src/luggage_planning/luggage_planning/joint_operation/connection.py:76`
- `src/luggage_planning/src/snapshot_joint_path_node.cpp:20`

```text
string request_id
string snapshot_id
string model_sha256
string scene_sha256
uint8[] scene_cdr
float64[6] start_joints
float64[6] goal_joints
moveit_msgs/Constraints path_constraints
float64 budget_s
---
string request_id
string snapshot_id
string model_sha256
string scene_sha256
bool complete
bool success
string reason
trajectory_msgs/JointTrajectory geometric_path
uint32 checked_states
string diagnostics_json
float64 elapsed_s
```


### luggage_msgs/srv/PrepareJointOperationV2

定义：`src/luggage_msgs/srv/PrepareJointOperationV2.srv`；非测试静态引用文件数：6。

- `src/luggage_gazebo/luggage_gazebo/operation_pickup.py:14`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py:34`
- `src/luggage_planning/luggage_planning/eval/operation_corpus.py:12`
- `src/luggage_planning/luggage_planning/joint_operation/prepare_node.py:19`
- `src/luggage_planning/luggage_planning/joint_operation/view_reprepare.py:114`
- `src/luggage_planning/luggage_planning/joint_operation/view_context.py:43`

```text
string request_id
luggage_msgs/DetectedLuggage detection
string observation_id
uint64 generation
string geometry_hash
uint64 expected_map_revision
string expected_map_epoch
string expected_model_sha256
bool robot_state_stamp_valid
uint64 robot_state_stamp_ns
float64[6] start_joints
string placement_task_mode
luggage_msgs/PoseContractV2[] slots
uint32 candidate_limit
float64 budget_s
---
bool success
string reason
luggage_msgs/JointOperationPlanV2 plan
string trace_json
float64 elapsed_s
luggage_msgs/SuctionSupportProbeV2[] unresolved_contacts
```


### luggage_msgs/srv/PreparePickupViewV2

定义：`src/luggage_msgs/srv/PreparePickupViewV2.srv`；非测试静态引用文件数：2。

- `src/luggage_planning/luggage_planning/joint_operation/view_owner.py:51`
- `src/luggage_planning/luggage_planning/joint_operation/view_execution_ports.py:23`

```text
string request_id
string task_request_id
string domain_sha256
string query_id
bool robot_state_stamp_valid
uint64 robot_state_stamp_ns
float64[6] start_joints
float64[] tilts_rad
float64[] azimuths_rad
float64[] distance_scales
float64 min_optical_z_m
float64 max_optical_z_m
uint32 max_view_proposals
uint32 max_ik_seeds
float64 budget_s
---
bool success
string reason
luggage_msgs/PickupViewPlanV2 plan
string trace_json
float64 elapsed_s
```


### luggage_msgs/srv/PreparePlacementPriorV2

定义：`src/luggage_msgs/srv/PreparePlacementPriorV2.srv`；非测试静态引用文件数：3。

- `src/luggage_planning/luggage_planning/placement_prior/client.py:44`
- `src/luggage_planning/luggage_planning/placement_prior/prefetch.py:17`
- `src/luggage_planning/scripts/place_prior_node.py:20`

```text
string request_id
bool measured
luggage_msgs/DetectedLuggage detection
float64[3] template_box_wdh
geometry_msgs/Pose[] template_box_from_tcp
luggage_msgs/PoseContractV2[] slots
string geometry_hash
uint64 expected_map_revision
uint32 max_slots
uint32 candidate_limit
float64 budget_s
---
bool success
string reason
bool measured
string snapshot_id
string geometry_hash
uint64 map_revision
string model_sha256
float64[3] box_wdh
luggage_msgs/SurfaceContractV2 surface
luggage_msgs/PlacementPriorChoiceV2[] choices
string trace_json
float64 elapsed_s
bool cache_hit
```


### luggage_msgs/srv/ProbeMotionSegment

定义：`src/luggage_msgs/srv/ProbeMotionSegment.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py:57`
- `src/luggage_planning/scripts/hardware_pick_driver.py:60`
- `src/luggage_planning/scripts/motion_planner_node.py:49`

```text
luggage_msgs/MotionSegment segment
---
bool success
string message
bool ik_ok
float64 fraction
int32 moveit_error_code
```


### luggage_msgs/srv/ProbeMotionSegmentV2

定义：`src/luggage_msgs/srv/ProbeMotionSegmentV2.srv`；非测试静态引用文件数：5。

- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:243`
- `src/luggage_planning/luggage_planning/motion/motion_v2_service.py:1`
- `src/luggage_planning/scripts/motion_planner_node.py:49`
- `src/luggage_description/luggage_description/runtime_manifest.py:25`
- `src/luggage_description/luggage_description/runtime_graph.py:21`

```text
luggage_msgs/MotionSegmentV2 segment
---
bool success
string message
bool ik_ok
float64 fraction
int32 moveit_error_code
luggage_msgs/BoundaryDiagnosticV2 diagnostic
```


### luggage_msgs/srv/QueryCargoCellsDenseV2

定义：`src/luggage_msgs/srv/QueryCargoCellsDenseV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/cargo_map_query_service.py:65`
- `src/luggage_mapping/luggage_mapping/grid_g.py:34`

```text
luggage_msgs/CargoMapQueryRequestV2 query
---
luggage_msgs/CargoMapQueryMetaV2 meta
uint8[] states
uint8[] active
```


### luggage_msgs/srv/QueryCargoCellsV2

定义：`src/luggage_msgs/srv/QueryCargoCellsV2.srv`；非测试静态引用文件数：1。

- `src/luggage_perception/luggage_perception/cargo_map_query_service.py:63`

```text
uint8 CELLS=0
uint8 FRONTIERS=1
uint8 INSTANCE=2
uint8 FRONTIER_COUNT=3
uint8 CELL=4
luggage_msgs/CargoMapQueryRequestV2 query
uint8 mode
uint8[] states
luggage_msgs/CargoMapQueryInstanceV2 instance
uint32[3] cell_index
---
luggage_msgs/CargoMapQueryMetaV2 meta
luggage_msgs/CargoMapCellV2[] cells
uint64 count
```


### luggage_msgs/srv/QueryCargoDistanceV2

定义：`src/luggage_msgs/srv/QueryCargoDistanceV2.srv`；非测试静态引用文件数：1。

- `src/luggage_perception/luggage_perception/cargo_map_query_service.py:64`

```text
uint8 SEPARATE_UNKNOWN=0
uint8 OCCUPIED_ONLY=1
luggage_msgs/CargoMapQueryRequestV2 query
geometry_msgs/Point[] points
float64 max_radius_m 0.30
uint8 unknown_policy
---
luggage_msgs/CargoMapQueryMetaV2 meta
luggage_msgs/CargoMapDistancePointV2[] results
```


### luggage_msgs/srv/RefineSnapshotToolTargetV2

定义：`src/luggage_msgs/srv/RefineSnapshotToolTargetV2.srv`；非测试静态引用文件数：2。

- `src/luggage_planning/luggage_planning/joint_operation/ik.py:43`
- `src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp:17`

```text
string request_id
string snapshot_id
string model_sha256
string scene_sha256
uint8[] scene_cdr
geometry_msgs/Pose world_from_tool
float64[6] seed_joints
float64 budget_s
---
string request_id
string snapshot_id
string model_sha256
string scene_sha256
bool complete
bool success
string reason
float64[6] joints
uint32 checked_states
string diagnostics_json
float64 elapsed_s
```


### luggage_msgs/srv/ReleaseSimBox

定义：`src/luggage_msgs/srv/ReleaseSimBox.srv`；非测试静态引用文件数：2。

- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py:39`
- `src/luggage_planning/luggage_planning/attachment/sim_physical_release.py:7`

```text
string model_name
uint64 expected_generation
---
bool success
string message
```


### luggage_msgs/srv/RemovePlacedBox

定义：`src/luggage_msgs/srv/RemovePlacedBox.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:62`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:58`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:9`

```text
SlotSpec slot
---
bool success
string message
```


### luggage_msgs/srv/RemovePlacedBoxV2

定义：`src/luggage_msgs/srv/RemovePlacedBoxV2.srv`；非测试静态引用文件数：4。

- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:57`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:442`
- `src/luggage_description/luggage_description/runtime_manifest.py:26`
- `src/luggage_description/luggage_description/runtime_graph.py:33`

```text
luggage_msgs/PoseContractV2 slot_pose
float64[3] size_wdh
uint64 expected_map_revision
string geometry_hash
string operation_id
string expected_epoch
string expected_content_digest
---
bool success
string message
uint64 resulting_map_revision
string status
string reason
string epoch
string content_digest
```


### luggage_msgs/srv/RemoveSceneBoxV2

定义：`src/luggage_msgs/srv/RemoveSceneBoxV2.srv`；非测试静态引用文件数：3。

- `src/luggage_planning/scripts/scene_manager_node.py:37`
- `src/luggage_description/luggage_description/runtime_manifest.py:25`
- `src/luggage_description/luggage_description/runtime_graph.py:29`

```text
string box_id
---
bool success
string message
```


### luggage_msgs/srv/ReprepareAfterPickupViewV2

定义：`src/luggage_msgs/srv/ReprepareAfterPickupViewV2.srv`；非测试静态引用文件数：4。

- `src/luggage_gazebo/luggage_gazebo/operation_pickup.py:14`
- `src/luggage_planning/luggage_planning/joint_operation/pickup_recovery.py:95`
- `src/luggage_planning/luggage_planning/joint_operation/view_continuation.py:76`
- `src/luggage_planning/luggage_planning/joint_operation/view_reprepare.py:30`

```text
string request_id
luggage_msgs/PickupViewPlanV2 previous_view
bool settled_stamp_valid
uint64 settled_stamp_ns
bool pickup_stationary
luggage_msgs/DetectedLuggage detection
uint64 generation
luggage_msgs/StationaryPickupPolicyV2 association_policy
uint32[2] information_sample_shape
float64 budget_s
---
bool success
string reason
luggage_msgs/JointOperationPlanV2 plan
luggage_msgs/DetectedLuggage detection
luggage_msgs/SuctionTopDomainV2 top_domain
bool associated
string association_json
string information_json
luggage_msgs/SuctionSupportProbeV2[] unresolved_contacts
string trace_json
float64 elapsed_s
```


### luggage_msgs/srv/ResetCargoMap

定义：`src/luggage_msgs/srv/ResetCargoMap.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/scripts/place_only_eval_driver.py:63`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:10`
- `src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py:284`

```text
---
bool success
string message
uint64 resulting_map_revision
string status
string epoch
string content_digest
```


### luggage_msgs/srv/ResetCargoMapV2

定义：`src/luggage_msgs/srv/ResetCargoMapV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/scripts/cargo_volume_mapper_node.py:59`
- `src/luggage_description/luggage_description/runtime_manifest.py:27`

```text
string reset_id
string expected_epoch
string reason
---
string status          # OK|ALREADY_PROCESSED|OPERATION_ID_CONFLICT|EPOCH_MISMATCH|RESET_ID_REQUIRED|REJECTED
string epoch           # epoch AFTER the reset (UUID string, empty on refusal)
uint64 generation      # lifecycle generation AFTER the reset
uint64 resulting_map_revision
string content_digest
```


### luggage_msgs/srv/RetainSuctionObservationV2

定义：`src/luggage_msgs/srv/RetainSuctionObservationV2.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/luggage_perception/frozen_suction_service.py:180`
- `src/luggage_planning/luggage_planning/joint_operation/actual_contact.py:55`

```text
string request_id
string observation_id
string domain_sha256
luggage_msgs/DetectedLuggage detection
uint64 generation
string expected_quality_policy_sha256
luggage_msgs/FrozenSuctionObservationV2 expected_binding
---
bool retained
string reason
luggage_msgs/FrozenSuctionObservationV2 binding
bool pickup_view_available
string pickup_view_reason
uint64 retained_observation_bytes
```


### luggage_msgs/srv/SelectPlacePath

定义：`src/luggage_msgs/srv/SelectPlacePath.srv`；非测试静态引用文件数：3。

- `src/luggage_gazebo/luggage_gazebo/planning_request_capture.py:1`
- `src/luggage_gazebo/launch/sim_world.launch.py:1171`
- `src/luggage_planning/scripts/trajectory_selector_node.py:2`

```text
string request_id
luggage_msgs/DetectedLuggage box
luggage_msgs/SlotSpec[] candidates
float64[] candidate_scores
string geometry_hash
int32 map_revision
geometry_msgs/Pose start_pose
float64[] start_joints
string[] excluded_candidate_ids
---
bool success
string reason_code
int32 slot_index
luggage_msgs/MotionSegment[] carry_segments
string selection_id
string path_source
string rows_json
string dump_path
```


### luggage_msgs/srv/SelectPlacePathV2

定义：`src/luggage_msgs/srv/SelectPlacePathV2.srv`；非测试静态引用文件数：16。

- `src/luggage_gazebo/luggage_gazebo/selection_capture.py:23`
- `src/luggage_gazebo/scripts/m3_three_box_driver.py:1007`
- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py:4`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:1373`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:1078`
- `src/luggage_packing/luggage_packing/placement_solver.py:1704`

```text
string request_id
float64[3] box_wdh
luggage_msgs/PoseContractV2[] slots
float64[] slot_scores
luggage_msgs/SurfaceContractV2 surface
float64[3] inner_size
string geometry_hash
uint64 map_revision
luggage_msgs/PoseContractV2 start_tcp
float64[] start_joints
luggage_msgs/PoseContractV2 grasp
string container_source_frame
string container_target_frame
float64[3] container_translation
float64[4] container_quaternion_xyzw
int64 container_stamp_ns
bool container_stamp_is_null
string[] excluded_ids
string box_id
uint64 generation
luggage_msgs/AttachmentGeometryV2 conservative_geometry
---
bool success
string reason_code
int32 slot_index
string selection_id
string path_source
string path_hash
luggage_msgs/MotionSegment[] carry_segments
luggage_msgs/PoseContractV2[] waypoint_poses
luggage_msgs/MotionSegmentV2[] motion_segments
string rows_json
string stage_timings_json
```


### luggage_msgs/srv/SetObserverPayloadMask

定义：`src/luggage_msgs/srv/SetObserverPayloadMask.srv`；非测试静态引用文件数：2。

- `src/luggage_perception/src/observer_payload_mask.hpp:12`
- `src/luggage_planning/luggage_planning/attachment/observer_payload_mask.py:9`

```text
uint8 NONE=0
uint8 PENDING=1
uint8 ATTACHED=2
uint8 state
string operation_id
string tool_frame
luggage_msgs/AttachmentGeometryV2 geometry
---
bool accepted
string reason
builtin_interfaces/Time effective_stamp
```


### luggage_msgs/srv/SpawnNextBox

定义：`src/luggage_msgs/srv/SpawnNextBox.srv`；非测试静态引用文件数：8。

- `src/luggage_gazebo/luggage_gazebo/operation_cycle.py:2`
- `src/luggage_gazebo/launch/sim_world.launch.py:1555`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py:64`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:55`
- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py:7`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py:34`

```text
---
DetectedLuggage box
bool success
string message
```


### luggage_msgs/srv/SyncPickupBox

定义：`src/luggage_msgs/srv/SyncPickupBox.srv`；非测试静态引用文件数：2。

- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:56`
- `src/luggage_gazebo/scripts/pickup_box_spawner_node.py:41`

```text
DetectedLuggage box
int32 expected_generation
---
bool success
string message
int32 generation
```


### luggage_msgs/srv/SyncStaticScene

定义：`src/luggage_msgs/srv/SyncStaticScene.srv`；非测试静态引用文件数：1。

- `src/luggage_planning/scripts/scene_manager_node.py:37`

```text
---
bool success
string message
```


### luggage_msgs/srv/TransitionAdmissionPhase

定义：`src/luggage_msgs/srv/TransitionAdmissionPhase.srv`；非测试静态引用文件数：2。

- `src/luggage_gazebo/scripts/place_smoke_driver.py:1751`
- `src/luggage_planning/scripts/trajectory_selector_node.py:121`

```text
string route_digest
string certification_id
string target_phase
bool detach_confirmed
string release_evidence
uint64 map_revision_after_release
---
bool success
string reason_code
string detail
```


### luggage_msgs/srv/VacuumCommand

定义：`src/luggage_msgs/srv/VacuumCommand.srv`；非测试静态引用文件数：7。

- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:18`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:8`
- `src/luggage_planning/luggage_planning/attachment/vacuum_gate.py:4`
- `src/luggage_planning/luggage_planning/pick/suction_retry_contracts.py:383`
- `src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py:420`
- `src/luggage_planning/scripts/hardware_pick_driver.py:60`

```text
bool enable
---
bool success
string message
```


### luggage_msgs/srv/VacuumCommandV2

定义：`src/luggage_msgs/srv/VacuumCommandV2.srv`；非测试静态引用文件数：8。

- `src/luggage_gazebo/scripts/m3_three_box_driver.py:1009`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:443`
- `src/luggage_planning/luggage_planning/attachment/attachment_frame_adapters.py:1`
- `src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py:41`
- `src/luggage_planning/luggage_planning/joint_operation/attachment.py:4`
- `src/luggage_planning/scripts/vacuum_controller_node.py:35`

```text
bool enable
string request_id
string scene_revision
string box_id
uint64 generation
luggage_msgs/DetectedLuggage measured_box
luggage_msgs/PoseContractV2 box_pose
bool has_grasp
luggage_msgs/PoseContractV2 grasp
---
bool success
string message
luggage_msgs/BoundaryDiagnosticV2 diagnostic
bool has_measured_attachment
luggage_msgs/PoseContractV2 measured_grasp
float64[3] attached_box_wdh
luggage_msgs/AttachmentGeometryV2 conservative_geometry
```


### luggage_msgs/srv/ValidatePoseV2

定义：`src/luggage_msgs/srv/ValidatePoseV2.srv`；非测试静态引用文件数：1。

- `src/luggage_description/luggage_description/runtime_manifest.py:28`

```text
luggage_msgs/PoseContractV2 pose
string profile
string interface_id
string producer
string consumer
string expected_request_id
string expected_scene_revision
string expected_time_basis
---
bool accepted
luggage_msgs/BoundaryDiagnosticV2 diagnostic
```


### luggage_msgs/srv/ValidateRouteV2

定义：`src/luggage_msgs/srv/ValidateRouteV2.srv`；非测试静态引用文件数：14。

- `src/luggage_planning/luggage_planning/capture/diagnostic_action_capture.py:192`
- `src/luggage_planning/luggage_planning/motion/moveit_state_validity.py:6`
- `src/luggage_planning/luggage_planning/routing/corridor_supergraph.py:885`
- `src/luggage_planning/luggage_planning/routing/moveit_edge_adapter.py:874`
- `src/luggage_planning/luggage_planning/routing/lattice.py:56`
- `src/luggage_planning/luggage_planning/routing/producer.py:156`

```text
string request_id
string scene_revision
string route_digest
string scene_digest
moveit_msgs/PlanningScene[] load_state_scenes
float64 max_sample_dt_ns
float64 max_sample_step_m
float64[] joint_velocity_limits
float64[] joint_acceleration_limits
uint32 distance_stride
float64 budget_s
luggage_msgs/RouteLegV2[] legs
---
int32 result
string detail
string request_id
string route_digest
string scene_digest
bool all_valid
luggage_msgs/RouteLegResultV2[] leg_results
string model_sha256
float64 service_time_ns
```


### luggage_msgs/srv/ValidateSelectedRoute

定义：`src/luggage_msgs/srv/ValidateSelectedRoute.srv`；非测试静态引用文件数：4。

- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py:336`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:831`
- `src/luggage_gazebo/scripts/pack_eval_driver.py:1083`
- `src/luggage_planning/scripts/trajectory_selector_node.py:97`

```text
string request_id
string scene_revision
string route_digest
float64[] current_joint_state
uint64 latest_map_revision
---
bool valid
string reason_code
string detail
float64 start_state_delta_rad
uint64 validated_map_revision
string certification_id
string[] leg_digests
float64 certify_ms
string[] leg_load_states
float64 verify_ms
```


### luggage_msgs/srv/VerifyPlacedBox

定义：`src/luggage_msgs/srv/VerifyPlacedBox.srv`；非测试静态引用文件数：1。

- `src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py:478`

```text
SlotSpec planned
---
bool success
string message
geometry_msgs/Pose actual_pose
float64 xy_error
float64 z_error
float64 yaw_error
float64 roll
float64 pitch
float64 drift
int32 point_count
float64 measured_width
float64 measured_depth
float64 measured_height
```


### luggage_msgs/action/AimCameraAtContainer

定义：`src/luggage_msgs/action/AimCameraAtContainer.action`；非测试静态引用文件数：0。

- 未检出类型名引用（不能据此直接删除）。

```text
string container_frame
float64 link6_xy_tolerance
float64 link6_z_tolerance
bool execute
---
bool success
bool already_there
float64[] joint_values
string message
---
string stage
```


### luggage_msgs/action/ExecuteJointOperationV2

定义：`src/luggage_msgs/action/ExecuteJointOperationV2.action`；非测试静态引用文件数：3。

- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py:32`
- `src/luggage_planning/luggage_planning/eval/operation_corpus.py:11`
- `src/luggage_planning/luggage_planning/joint_operation/runtime.py:67`

```text
luggage_msgs/JointOperationPlanV2 plan
luggage_msgs/DetectedLuggage detection
luggage_msgs/SuctionTopDomainV2 top_domain
float64 budget_s
---
bool success
string outcome
string reason
bool may_have_payload
bool motion_terminal
luggage_msgs/OperationMapSourceV2 final_map_source
---
string request_id
string stage
uint32 next_leg_index
```


### luggage_msgs/action/ExecutePickupViewV2

定义：`src/luggage_msgs/action/ExecutePickupViewV2.action`；非测试静态引用文件数：3。

- `src/luggage_gazebo/luggage_gazebo/operation_pickup.py:13`
- `src/luggage_planning/luggage_planning/joint_operation/pickup_recovery.py:93`
- `src/luggage_planning/luggage_planning/joint_operation/view_execution.py:23`

```text
string pickup_task_id
luggage_msgs/PreparePickupViewRequestV2 preparation
uint32 max_extra_view_motions
float64 total_recovery_budget_s
float64 budget_s
---
bool success
string reason
bool submitted
bool motion_terminal
bool may_have_payload
bool settled_stamp_valid
uint64 settled_stamp_ns
uint32 dispatched_motions
float64 recovery_elapsed_s
luggage_msgs/PickupViewPlanV2 plan
---
string pickup_task_id
string stage
uint32 dispatched_motions
```


### luggage_msgs/action/GoToJointValues

定义：`src/luggage_msgs/action/GoToJointValues.action`；非测试静态引用文件数：0。

- 未检出类型名引用（不能据此直接删除）。

```text
float64[] values
string[] joint_names
---
bool success
bool already_there
string message
---
string stage
float64 remaining_error
```


### luggage_msgs/action/GoToRobotPose

定义：`src/luggage_msgs/action/GoToRobotPose.action`；非测试静态引用文件数：9。

- `src/luggage_gazebo/launch/sim_world.launch.py:1454`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:582`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:1100`
- `src/luggage_planning/launch/hardware_pick.launch.py:488`
- `src/luggage_planning/luggage_planning/deploy/named_robot_poses.py:1`
- `src/luggage_planning/luggage_planning/motion/motion_executor.py:497`

```text
string pose_name
---
bool success
bool already_there
string message
---
string stage
float64 remaining_error
```


### luggage_msgs/action/PlanMotion

定义：`src/luggage_msgs/action/PlanMotion.action`；非测试静态引用文件数：9。

- `src/luggage_gazebo/luggage_gazebo/eval_metrics.py:7`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py:10`
- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:48`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:31`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:41`
- `src/luggage_planning/luggage_planning/pick/suction_retry_contracts.py:614`

```text
MotionSegment segment
---
bool success
string message
float64 fraction
bool used_ompl_fallback
int32 moveit_error_code
string settle_json
---
string stage
string segment_name
float64 fraction
```


### luggage_msgs/action/PlanMotionV2

定义：`src/luggage_msgs/action/PlanMotionV2.action`；非测试静态引用文件数：10。

- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py:1223`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py:474`
- `src/luggage_gazebo/scripts/place_smoke_driver.py:2185`
- `src/luggage_planning/luggage_planning/deploy/typed_driver_adapter.py:321`
- `src/luggage_planning/luggage_planning/motion/motion_v2_service.py:1`
- `src/luggage_planning/luggage_planning/routing/producer.py:3451`

```text
luggage_msgs/MotionSegmentV2 segment
string route_digest
string certification_id
uint64 admission_map_revision
string admission_leg_digest
string admission_load_state
---
bool success
string message
float64 fraction
bool used_ompl_fallback
int32 moveit_error_code
string settle_json
float64 admission_check_ms
luggage_msgs/BoundaryDiagnosticV2 diagnostic
---
string stage
string segment_name
float64 fraction
```


### luggage_msgs/action/PlanNextCargoView

定义：`src/luggage_msgs/action/PlanNextCargoView.action`；非测试静态引用文件数：1。

- `src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py:355`

```text
uint32 SCHEMA_VERSION=1
uint32 schema_version
string mode
string session_id
string geometry_hash
int64 map_revision
builtin_interfaces/Time snapshot_stamp_start
builtin_interfaces/Time snapshot_stamp_end
float64[] current_joint_values
string[] joint_names
int32 views_used
bool reset_session
bool preview_only
---
uint32 schema_version
bool success
bool done
string message
string reason_code
string policy_id
string proposal_schema_id
string view_request_id
float64[] joint_values
string[] joint_names
int32 view_index
geometry_msgs/Pose camera_pose
geometry_msgs/Pose[] waypoints
string plan_type
string stage
string diagnostics
string candidate_id
string lane_id
float64 insertion_depth
int64 expected_map_revision
int64 map_revision
string geometry_hash
builtin_interfaces/Time source_acquisition_stamp
---
uint32 schema_version
string stage
string candidate_id
string policy_id
string reason_code
int64 map_revision
```


### luggage_msgs/action/ValidateMotionSequence

定义：`src/luggage_msgs/action/ValidateMotionSequence.action`；非测试静态引用文件数：0。

- 未检出类型名引用（不能据此直接删除）。

```text
MotionSegment[] segments
---
bool success
string message
string rejection_reason
float64 minimum_cartesian_fraction
float64 minimum_joint_margin
float64 manipulability
bool retreat_feasible
---
int32 segment_index
string segment_name
string stage
```


### uld_occ_observer/srv/CheckpointObservation

定义：`src/uld_occ_observer/srv/CheckpointObservation.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:903`

```text
string operation
string path
uint64 expected_epoch
---
string status
uint64 epoch
```


### uld_occ_observer/srv/GetObservationStatus

定义：`src/uld_occ_observer/srv/GetObservationStatus.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:926`

```text
uint64 epoch
string sensor_id
string observation_id
---
string status
uld_occ_observer/UpdateReceipt receipt
uld_occ_observer/ValidityStamp validity
string last_reset_id
string validity_events_json
```


### uld_occ_observer/srv/GetResourceUsage

定义：`src/uld_occ_observer/srv/GetResourceUsage.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:971`

```text
bool include_ownership_trace
---
string status
uint64 shared_block_bytes
uint64 shared_block_bytes_peak
uint64 old_view_block_bytes
uint64 view_directory_entries
uint64 view_directory_entries_peak
uint64 surface_cache_bytes
uint64 surface_cache_bytes_peak
uint64 inflight_response_bytes
uint64 inflight_response_bytes_peak
uint64 entry_queue_messages
uint64 entry_queue_messages_peak
uint64 receipt_ledger_records
uint64 receipt_ledger_records_peak
uint64 entry_queue_payload_bytes
uint64 entry_queue_payload_bytes_peak
uint64 receipt_ledger_bytes
uint64 receipt_ledger_bytes_peak
uint64 completion_records
uint64 completion_records_peak
uint64 read_view_bytes
uint64 read_view_bytes_peak
uint64 cache_bytes
uint64 cache_bytes_peak
uint64 read_view_cache_bytes_peak
uint64 entry_queue_allocated_bytes
uint64 view_directory_bytes
uint64 view_directory_bytes_peak
uint64 lease_view_block_bytes
uint64 retained_view_block_bytes
uint64 client_held_view_block_bytes
uint64 lease_view_directory_entries
uint64 retained_view_directory_entries
uint64 client_held_view_directory_entries
uint64 external_surface_buffer_bytes
uint64 store_tree_bytes
bool uncovered_allocations
string certification
string[] uncovered_classes
string ownership_trace_json
uint64 ownership_allocated_total
uint64 ownership_released_total
uint64 ownership_dropped_live
```


### uld_occ_observer/srv/GetSnapshot

定义：`src/uld_occ_observer/srv/GetSnapshot.srv`；非测试静态引用文件数：3。

- `src/uld_occ_observer/scripts/occ_surface_bridge.py:194`
- `src/uld_occ_observer/src/observer_node.cpp:591`
- `src/luggage_mapping/luggage_mapping/observer.py:182`

```text
uint64 expected_epoch
bool exact_revision
uint64 expected_revision
int64 max_age_ms
bool allow_stale
---
string status
string handle
uld_occ_observer/SnapshotIdentity identity
int64 age_ns
bool stale
uld_occ_observer/ValidityStamp validity
```


### uld_occ_observer/srv/GetValidity

定义：`src/uld_occ_observer/srv/GetValidity.srv`；非测试静态引用文件数：4。

- `src/uld_occ_observer/src/observer_node.cpp:952`
- `src/luggage_packing/scripts/placement_planner_node.py:411`
- `src/luggage_mapping/luggage_mapping/session.py:13`
- `src/luggage_mapping/luggage_mapping/observer.py:365`

```text
---
string state
uint64 epoch
uint64 generation
string reason
string reset_id
int64 transition_mono_ns
uint64 map_revision
uint64 observed_revision
int64 last_integrated_stamp_ns
string geometry_hash
string config_digest
string clock_domain
string events_json
```


### uld_occ_observer/srv/InitializeEmpty

定义：`src/uld_occ_observer/srv/InitializeEmpty.srv`；非测试静态引用文件数：2。

- `src/uld_occ_observer/src/observer_node.cpp:853`
- `src/luggage_mapping/luggage_mapping/session.py:13`

```text
uint64 expected_epoch
string geometry_hash
string config_digest
string declaration_id
string declared_by
---
string status
uld_occ_observer/SnapshotIdentity identity
uld_occ_observer/ValidityStamp validity
```


### uld_occ_observer/srv/IntegrateObservation

定义：`src/uld_occ_observer/srv/IntegrateObservation.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:530`

```text
string sensor_id
string observation_id
string clock_domain
string geometry_hash
uint64 epoch
sensor_msgs/PointCloud2 cloud
geometry_msgs/TransformStamped uld_from_optical
---
uld_occ_observer/UpdateReceipt receipt
```


### uld_occ_observer/srv/QueryFreespace

定义：`src/uld_occ_observer/srv/QueryFreespace.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:747`

```text
string handle
float64 box_length
float64 box_width
float64 box_height
uint8 yaw_mode
uint64 cursor
uint32 limit
---
string status
uld_occ_observer/SnapshotIdentity identity
int64 age_ns
uint64 next_cursor
bool done
int32[] cell_x
int32[] cell_y
int32[] cell_z
float64[] origin_x
float64[] origin_y
float64[] origin_z
uint32[] yaw_deg
float32[] support_ratio
uint8[] support_kind
int32[] verify_begin
int32[] verify_end
uint64 grid_total
uint64 feasible_total
uint64 rejected_out_of_domain
uint64 rejected_collision
uint64 rejected_clearance
uint64 rejected_unknown
uint64 rejected_support
float64 support_tol_m
float64 min_support_ratio
float64 clearance_margin_m
float64 same_layer_clearance_m
float64 resolution
int32[3] region_begin
int32[3] region_end
float64 repository_wait_ms
float64 enumerate_ms
float64 response_fill_ms
float64 server_total_ms
uld_occ_observer/ValidityStamp validity
```


### uld_occ_observer/srv/ReadCells

定义：`src/uld_occ_observer/srv/ReadCells.srv`；非测试静态引用文件数：3。

- `src/uld_occ_observer/src/observer_node.cpp:634`
- `src/luggage_packing/luggage_packing/placement_solver.py:1187`
- `src/luggage_mapping/luggage_mapping/observer.py:76`

```text
string handle
int32[3] begin
int32[3] end
uint64 cursor
uint32 limit
---
string status
uld_occ_observer/SnapshotIdentity identity
uint64 next_cursor
bool done
uint8[] states
float32[] log_odds
uint8[] evidence_sources
float64 repository_wait_ms
float64 store_wait_ms
float64 surface_build_ms
float64 response_fill_ms
float64 server_total_ms
uld_occ_observer/ValidityStamp validity
```


### uld_occ_observer/srv/ReadSurface

定义：`src/uld_occ_observer/srv/ReadSurface.srv`；非测试静态引用文件数：4。

- `src/uld_occ_observer/scripts/occ_surface_bridge.py:194`
- `src/uld_occ_observer/src/observer_node.cpp:685`
- `src/luggage_packing/scripts/placement_planner_node.py:1188`
- `src/luggage_mapping/luggage_mapping/observer.py:76`

```text
string handle
uint64 cursor
uint32 limit
---
string status
uld_occ_observer/SnapshotIdentity identity
uint64 next_cursor
bool done
int32[] x
int32[] y
uint32[] active_count
uint32[] known_count
bool[] has_occupied
float64[] top_z
float64 repository_wait_ms
float64 store_wait_ms
float64 surface_build_ms
float64 response_fill_ms
float64 server_total_ms
uld_occ_observer/ValidityStamp validity
```


### uld_occ_observer/srv/ReleaseSnapshot

定义：`src/uld_occ_observer/srv/ReleaseSnapshot.srv`；非测试静态引用文件数：3。

- `src/uld_occ_observer/scripts/occ_surface_bridge.py:194`
- `src/uld_occ_observer/src/observer_node.cpp:742`
- `src/luggage_mapping/luggage_mapping/observer.py:182`

```text
string handle
---
string status
```


### uld_occ_observer/srv/ResetObservation

定义：`src/uld_occ_observer/srv/ResetObservation.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:876`

```text
uint64 expected_epoch
string reset_id
string reason
---
string status
uint64 epoch
```


### uld_occ_observer/srv/SetBehaviorHook

定义：`src/uld_occ_observer/srv/SetBehaviorHook.srv`；非测试静态引用文件数：1。

- `src/uld_occ_observer/src/observer_node.cpp:1073`

```text
string name
int64 value
---
bool accepted
string status
```


### uld_occ_observer/srv/WaitSnapshot

定义：`src/uld_occ_observer/srv/WaitSnapshot.srv`；非测试静态引用文件数：2。

- `src/uld_occ_observer/src/observer_node.cpp:59`
- `src/uld_occ_observer/include/uld_occ_observer/snapshot_wait_board.hpp:12`

```text
uint64 expected_epoch
string sensor_id
string observation_id
int64 max_age_ms
int64 timeout_ms
---
string status
string reason
string handle
uld_occ_observer/SnapshotIdentity identity
int64 age_ns
uld_occ_observer/ValidityStamp validity
```
