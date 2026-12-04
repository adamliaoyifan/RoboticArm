# 装箱调用路线整理与接口处置记录

- branch: `refactor/packing-call-route-consolidation-20261116`
- implementation_revision: `341f0cc3`
- approved_plan_revision: `faef8b36`
- scope: O + Depth；G冻结；本记录不授予实机动作权限

## 生产入口与调用方向

```mermaid
flowchart TD
  P[hardware_packing / joint_operation 仿真 profile] --> A[PrepareJointOperationV2]
  A --> M[O lease + 完整静态场景 + 实测抓取观测]
  M --> Q[placement 提案与实际吸附候选绑定]
  Q --> G[AttachmentGeometry]
  G --> H[实测落稳支撑 + 释放包络空间准入]
  H --> N[native 局部分支 / 开口连接 / 完整认证]
  N --> B[保留整链计划和事件屏障]
  B --> E[ExecuteJointOperationV2 唯一运动 owner]
  E --> R[实测 attachment / 地图复核 / 释放后观测 / 退出]
  I[独立抓取工具] --> K[BuildMotionSequenceV2 分阶段]
  K --> S[共享快照 / 几何 / native 规划核心]
  D[Compute / Select / Probe 只读诊断] --> S
  I --> X[显式 PlanMotionV2 / VacuumCommandV2]
```

装箱失败不自动转入“抓后再计算放置”。独立抓取后保持或显式释放，
不把已抓箱子交给另一份从抓前开始的装箱计划。

|入口|安装后的职责|动作边界|验证|
|---|---|---|---|
|`hardware_packing.launch.py`|一套 O owner、整链 prepare、整链 execute、共享 native 后端、场景与真空|启动不发动作；显式 Prepare/Execute|无动作 launch composition 测试；未启动硬件|
|`hardware_pick.launch.py` 默认 isolated_pick|独立抓取/调试、检测、吸附重试、DI0、保持、显式释放|Build 返回关节轨迹，PlanMotionV2 显式执行|阶段/重试契约测试、实际端点 census；未实机验收|
|`planning_diagnostics.launch.py`|Compute/Select/Build/Probe 只读规划|无真空和执行 action owner，不创建第二个地图 owner|composition 测试、真实服务调用，零执行/真空调用|
|`sim_world.launch.py` 默认 profile|整链仿真|同一 Prepare/Execute，保留仿真物理管理隔离|完整模型三箱记录见主进度报告|
|显式 legacy profile/flag|过渡期旧行为与冻结 fixture|不得混入整链生产 profile|错误混用在注册动作前拒绝|

只读诊断接入已有生产栈时 `start_native_backends=false`，复用既有 native
服务。参数文件必须给同一完整模型、场景、O owner配置、原生分辨率和碰撞
策略。不能仅通过改 namespace 声称身份一致。独立 Build 的输出没有装箱
执行权；载箱 Select 的退出现象是“假设释放后”场景认证，不会真的释放。

## 保留接口及实际核心

|接口|输入权威|输出/认证范围|核心位置|
|---|---|---|---|
|Prepare/ExecuteJointOperationV2|冻结抓前观测、O来源、完整模型、实际候选G和起始状态|绑定整链、事件屏障、执行及最新证据复核|`joint_operation/`|
|ComputePlacementV2|同一 O 来源 + 具体 AttachmentGeometry；box_wdh仅实测交叉核对|名义落稳目标 + geometry digest/source/release gap，无动作权|packing `placement_query` / `SelectedPoseAdmission`|
|SelectPlacePathV2|G、完整 O 来源、调用方给出的 slots、起始关节/完整位姿|载箱进入/释放/假设卸载退出的原生关节轨迹与证书|`standalone/select.py`、`place_path.py`，共享 native ports/aperture|
|BuildMotionSequenceV2|pick阶段实测候选；attached_exit阶段实际G与当前场景；retry阶段明确反向提案|分阶段已认证关节轨迹/source/digest/certificates|`isolated_pick/service.py` + `standalone/`|
|ProbeMotionSegmentV2|typed segment、可选绑定来源；场景载箱时必须给实际G|真实 native 完整碰撞认证，不能凭关节点结构返回成功|`standalone/probe.py`|
|PlanMotionV2|隔离工具的已生成关节轨迹|受共同 motion ownership 约束的显式执行；装箱生产不注册|motion owner|
|VacuumCommandV2|共同吸附边界的实测输入与状态|确认实际吸附关系/释放状态|既有真空 owner|
|PreparePlacementPriorV2|明确只读提案输入|候选诊断，不发动作、没有装箱执行权|placement_prior；不替代整链|

几何权威在 `luggage_description.payload_geometry`。packing 只消费只读视图；
planning 旧 import 路径重导出同一类，保持异常、digest 和冻结规则一致。
实测几何负责支撑/吸盘/关联，完整保守包络负责释放和搬运空间；没有第二次
自行膨胀。具体抓取未绑定前的 placement 只是提案，不宣称最终可运动。

Build 原有 slot/grasp/container 放置字段是历史 wire 残留，不提供独立装箱
编排；新增 phase 明确 pick/attached_exit/retry_reverse/named_pose。O Select
没有 live instance/generation owner，因此旧 box_id/generation 身份声明必须
为空/0；它核验实际 attached body，不能用调用方自报 ID 认证身份。

## 旧接口的退役边界与保留债务

|对象|本轮处置|仍保留的内容及原因|
|---|---|---|
|v1 BuildMotionSequence / SelectPlacePath 服务|默认和显式兼容均无服务注册；清除独立抓取 readiness/client 依赖|IDL仍被历史仿真工具引用；当前测试已解除依赖，尚未物理删除|
|v1 PlanMotion/Probe/Vacuum/Compute/GoToRobotPose|生产禁用；仅显式 compatibility 注册|过渡期兼容实现；不声称IDL和实现已全删|
|旧 Select 验证/观测/转换辅助端点|仅显式 compatibility 注册|冻结G/旧fixture使用，不纳入新O默认路线|
|hardware_pick_driver 抓后分段装箱|分支移除，旧开关在 ROS 初始化前报错|保留独立抓取候选、重试、DI0、保持、显式释放|
|hardware_pick_driver 默认旧 v1传输|默认 typed V2；`--compatibility-v1` 才启用旧传输|不会自动降级|
|旧仿真/探针工具|不是生产入口；仍有旧wire引用|见下列明细；不能据其存在认定新生产还在调用旧服务|

尚存旧 Build/Select wire 引用（源码静态事实，**不是运行证明**）：

- `src/luggage_gazebo/scripts/pick_retreat_eval_driver.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
- `src/luggage_gazebo/scripts/place_only_eval_driver.py`
- `scripts/todo3_pick_driver.py`
- `scripts/select_place_path_probe.py`

旧 orchestration 原型及其专属 fixture 已按后续授权移除。六个无消费者 IDL 和
ROS1 专属三个 IDL 已退出源码生成；ROS1 源码/专属 IDL 保留带哈希归档。
三个仅原型名称引用的 IDL 经 2026-11-17 用户追加授权，也已删除定义和生成声明，
累计 12 个退役 IDL。具体函数调用与保留代码的历史目的见
[清理记录](LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md)。生产安装尚未覆盖重建，
不能把源码退役说成现有 install-production 已清理。

这些工具的 v1 Build/Select 路线不能对新默认栈工作，不应再作为本轮验收入口。
若要完全删除IDL，需要将上述历史工具归档/退役。当前消息测试已经改用
BuildMotionSequenceV2、SelectPlacePathV2 和 PlanMotionV2；候选观测及显式候选 ID
的 wire 保留检查继续存在。146项相关回归通过；移除两个旧服务类型导出后，
126项目标测试仍通过，均零跳过。证据见
`docs/status/evidence/retired_service_test_migration/20261116/run02/`。
G保持冻结，旧离线fixture不用于证明G整链通过。

## 几何、地图与数值核对

- 保持原包络 growth、5cm release gap、模型和Policy评分；没有2mm一律忽略，
  没有为了仿真包络覆盖问题扩大/缩小几何或调整感知。
- O内容digest只哈希实际网格、支撑/置信度、原生状态及几何/配置；请求ID、
  观测编号和时间独立保留。相同内容可以共享认证输入，但不刷新原证据年龄。
- 当前实机配置延续原有0.05m侧向/垂向O障碍余量；仿真profile显式0.02m/0。
  本轮未统一或调小这些策略数值，场景使用各自明确配置；不能跨profile比较
  规划耗时后宣称算法改进。
- 开口、局部路径和完整碰撞仍由相同 native 核心决定，geometry gate 不证明IK
  可达。归档深处63个局部请求的branch结果没有变化；56个空间拒绝被提前定位。

## 验证依据与可重放入口

- `source_after/call_routes.json`: 283文件、228静态RPC/action站点，逐文件hash；
  与旧清单的采集目录范围不同，不能把数量差当作清除了多少实际RPC。
- `route_profiles02/summary.json`: 五个实际MotionPlannerNode profile，零副作用。
- `retained_services07/summary.json`: 四个V2各合法/冲突请求，实际O/native核心。
- `matrix04/summary.json`: 96入口单元，384安全/靠墙比较；64个任务层不适用
  子比较显式记录。refresh的native认证是spy，此项只验几何契约。
- `deep_replay01/`: 63个归档请求各一次；未知、ULD、O障碍不丢失。
- `build08/manifest.json` + `install08.json`: 稳定构建、261安装检查通过。
- `three_box01/` 为build04；`three_box02/` 为最终源码build08，结果单列，不能混用。

以上相对证据路径均在
`docs/status/evidence/call_route_consolidation/20261116/`。
源码依赖、端点注册、真实RPC、实际执行分别列证据，不相互替代。

2026-11-17 补充：已复核上述三箱的实际 prefix、build08 回执、安装检查和7份
运行源码归档哈希。完整三箱使用当时已更新的 install-production；后续 IDL 清理
只在独立构建目录验证。PF-A1 过时源码检查也已清理，详见
[源码检查与验收来源复核](SOURCE_AUDIT_PROVENANCE_20261117.md)。
