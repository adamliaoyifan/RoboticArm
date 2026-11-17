# 提交历史与架构演化：哪些保留，哪些退役

**当前复杂度主要来自三代路线叠加，以及迁移结束后没有同步退出的辅助实现。不能把所有旧代码归为错误设计。**
本轮找到 **3 个可优先处理的小范围删除候选，涉及 4 个函数、105 行函数体**；
另有包装层、原型、参考节点和研究工具适合成组归档。所有删除建议均未实施，
删除后的运行验证为 `not_evaluated`。保留当前工作区其他人的清理工作。

## 范围与证据等级

- 冻结产品基线：`a068f91b708d31b329fe6110af6ae618242520af`。
- 索引其全部 **1,747 个可达提交**，包括合并祖先；作者日期覆盖 2026-09-04 至
  2026-11-17。不是只看最近一个月，也不是逐行审阅全部历史 diff。
- 106 个本地 ref 单独记录，其中 60 个不是基线的祖先；这些分支独有代码未被
  当作当前产品。未 fetch，也未恢复不可访问的聊天、丢弃修改或初始导入之前的历史。
- 围绕 24 个设计单元检查 34 份选定原始提交 diff、66 份成功取得的当前源码/
  契约快照，并保存路径历史、静态引用与初始 dirty 清单。
- 用于引用扫描的 2,519 个普通文件逐一核对 Git blob 身份；清单见
  `snapshot_manifest.json`。这是分析输入完整性检查，不是全库行为审计。
- 当前源码读取以 `git archive` 的冻结快照为准。HEAD、未提交工作区、安装目录
  分开记录；当前文件路径的超链接仅方便定位，精确字节以证据快照为准。

“有意为之”指提交说明、实际 diff 或规范明确表达的约束，不推断作者心理，
也不把 Git Author 字段当作真实决策者身份。“没有静态消费者”只支持缩小调查范围，
不证明外部脚本、动态导入或已运行进程不存在。

方法与原始输入见 [baseline](../evidence/architecture_evolution/20261117/baseline.json)、
[完整提交索引](../evidence/architecture_evolution/20261117/commits.json)、
[逐项账本](../evidence/architecture_evolution/20261117/ledger.json)。
账本的 `V1`–`V8` 是后续清理的验证程序，均未在本轮执行；涉及真实 native、
历史 dump 或接口构建的任务，尚须冻结完整输入集合后才能派发。

## 架构如何走到今天

|阶段|代表提交|当时要解决的问题|今天留下了什么|
|---|---|---|---|
|9/4 初始快照与 SIM-R1 原型|`abdf8811`、`e40df980`、`713cfbb6`|工作区已有参考实现；用纯 reducer 提前表达 START、探索、恢复和 request 关联|原型的状态/效果意图保留，但没有成为当前执行适配器。初始快照内算法更早的设计讨论缺失|
|9/4–9/22 几何与深度主链|`7af40220`、`7bd6ac8e`、`12a7998d`|统一 ULD hull；分离 payload 所有权；明确 Depth-primary 实测输入|几何/观测边界仍必要；YOLO 旧整链归档不代表语义实例识别过期|
|9/29–10/2 严格 v2、timed route|`4f8801bb`、`904a6de2`、`9e45b00a`|消除隐式帧转换及旧几何选择/执行旁路；由认证路径产生 timed joint legs|底层契约活跃，上层迁移包装、旧消息复制/编码函数没有一同退出|
|10/7–10/22 分段路径问题诊断|`07beb458`、`17859a72`、`437d9eaa`、`a7a47551`、`99989272`|地图事务、第二箱走廊、长退避连续性、搜索超时与实测保守包络|留下有价值的历史重放、未接入算法和特定诊断预算；不能把旧实验常量直接用于当前生产|
|11/10 数据含义显式化|`a32800a6`|纠正 size 字段携带绝对 ceiling 的双重语义|新 producer 用明确坐标；旧 v3 档案仍需要限定兼容读取|
|11/11–11/14 整链与共享证据|`6c0cd41d`、`911e03d4`、`ea19c48c`、`9ea2c453`、`493a454c`|绑定抓前到退出的计划/屏障；统一 O 读取；原生模型自遮挡；有证明的约束复用|这是当前主设计，不是应全部剥离的临时 workaround|
|11/12–11/16 模块与入口收敛|`ba3a1cde`→`27248965`、`b96a0d23`、`cffc2c23`、`299bd2b6`、`eab69ea0`、`341f0cc3`|修正整头舱口投影误拒；按职责分包；统一附件几何；隔离独立抓取、诊断和整链执行|生产职责清楚了，但辅助函数、旧工具、IDL、配置和迁移元数据仍需分别退出|

提交日期不能替代拓扑或正确性证明；上述时间线按设计事件组织。
完整 SHA 和原说明见 [timeline](../evidence/architecture_evolution/20261117/timeline.json)。

```mermaid
flowchart LR
  V[旧 pose / 分段路线] --> T[timed route 与严格 v2]
  T --> J[抓前绑定完整 Prepare/Execute]
  T --> F[显式兼容 / 历史重放]
  J --> I[独立抓取：phased Build]
  J --> D[只读诊断：共享 native 核心]
  P[早期 SIM-R1 reducer] -.意图与约束.-> J
```

这里的“意图与约束”不是 reducer 已被线上调用的证明；实际整链边界由另一套
owner/adapter 承担。规范中的 START 等要求不会因原型退役而失效。

## 有意保留、当前不能清除的设计

1. **完整计划、唯一动作 owner 和执行屏障。** 旧路线容易变成抓后再算放置，
   或认证 A 却执行 B。当前默认装箱只走 Prepare/Execute；独立抓取与只读诊断
   分开提供能力。混用执行 owner 在注册 action 前拒绝。它解决的是持续存在的
   一致性问题。见 A01 与 [实际注册边界](../evidence/architecture_evolution/20261117/probes/source-15.txt)。
2. **共享 snapshot、唯一地图写入方，以及 O/G 不同的来源身份。** G 的旧事务
   owner 和 O lease 的职责不是简单重复；共享层约束同一份证据、原生分辨率、
   初始化和 epoch。当前 O 优先不授权删 G 或抹掉后端差异。见 A02 与
   [snapshot 契约](../evidence/architecture_evolution/20261117/probes/boundary-source-mapping-snapshot.txt)。
3. **底层几何、严格帧与薄重导出。** `luggage_description.payload_geometry`
   是统一实现；planning 中几行 import 是兼容导出，不是第二次包络膨胀。
   真正可减的是多余包装和死函数，不是统一核心。见 A03 与
   [几何下沉 diff](../evidence/architecture_evolution/20261117/probes/diff-cffc2c23f5.txt)。
4. **内容身份与采集身份分离，约束变弱时有条件复用。** 新观测不能给旧证据
   续命；复用要求当前障碍包含于已认证约束等明确条件。实现存在不证明实际
   缓存收益。见 A04 与 [复用条件](../evidence/architecture_evolution/20261117/probes/diff-493a454c65.txt)。
5. **实际 URDF 自遮挡、采集时刻 TF、语义实例和独立传感器语义。** 旧 ROS1
   自滤器可以退役，但当前 native mask 仍是观测地图所需能力。
   Depth-primary 也不等于“语义/CLIP/Livox 都不需要”。见 A05/A06。

## 最先可以处理的三个小范围候选

|编号|历史目的与失去作用的证据|建议删除范围|必须保留/先处理|
|---|---|---|---|
|D01 `_copy_segments`|9/30 world-TCP 改造期复制旧消息；当前只有定义，真实输出走 route 编码|20 行函数及确实无用的 import|整个 `place_service` 和仍被节点调用的 `handle_build_v2` 保留|
|D02 `_build_motion_messages`|早期 F15 typed 编码；当前零调用，`test_st09_typed_build` 只有一个未使用 import|28 行函数及该单个测试 import|typed 身份、真实 CDR、timed joint legs、拒绝 place fallback 的测试继续保留|
|D03 `fixed_tool_vertices` + `_mesh_path`|11/13 明确取消整头投影：相机可留在舱外，整头投影会误拒。生产和 native 测试的调用已移除|两函数共 57 行及私有依赖|先保留模块 stub，不能直接删整个文件；payload 截面提案和完整模型碰撞继续保留|

D03 是最明确的“旧假设已被推翻、辅助实现仍留下”的案例。
[原始撤销 diff](../evidence/architecture_evolution/20261117/probes/diff-27248965e9.txt)
同时删除了 `prepare_node` 和 native 测试的函数调用，并写明原因。
D01/D02 见 [原始旁路替代](../evidence/architecture_evolution/20261117/probes/diff-9e45b00aaf.txt)、
[当前函数](../evidence/architecture_evolution/20261117/probes/source-05.txt)、
[实际测试](../evidence/architecture_evolution/20261117/probes/extra-source-19.txt)。
105 行是 AST 记录的函数体范围相加，不是性能收益或可删除模块总规模。

**D03 不能直接整文件删除的原因值得特别保留：**
`python_module_layout.json` 是清除旧安装路径的迁移清单，不是运行时 import alias。
build 会先要求每个新目标同时存在于源码和安装目录，再清旧文件；check_install
还检查新路径可导入、旧路径不可导入。因此删文件会破坏现有部署守卫。
完整退役模块需另做退役元数据设计或继续保留 stub，不能顺手删映射来绕过检查。
见 D16 与 [实际清理逻辑](../evidence/architecture_evolution/20261117/probes/extra-source-05.txt)。

以上是源码证据最强、行为范围最小的**建议删除项**；本轮没有运行删除变体，
不能称为“删除后全流程已验收”。后续按账本 V1/V2 做受影响回归及干净构建/
安装来源检查；若直接删除模块，V2 的条件已不满足，必须重新定义迁移范围。

## 应成组归档，或尚有消费者而不能直接删

|编号|判断|安全退出方式与剩余证据|
|---|---|---|
|D04 planning 的 `adapters.frame_message_adapters`|ST01 上层隔离包装，静态只剩迁移测试|把测试的单位/帧/错误诊断约束落到底层真实入口，再归档包装。perception 的同名模块仍被节点使用，不能一起删|
|D05 `retreat_continuation`|长退避小步 IK 的算法实现，仅专属测试调用|归档研究实现/测试并保留重放条件；不能说长退避问题已经消失，也不能宣称曾在线改善退避|
|D06 `capture.ik_diagnostics`|早期实验单行 JSON formatter，仅专属测试调用|可归档 formatter 与实验格式说明；初始快照以前的动机不可恢复，不能虚构它解决过什么线上故障|
|D07 Python `RobotSelfPointFilter`|ROS1 relay/world mapper 及专属测试消费；当前 O 有新的 URDF mask|与 ROS1 参考节点一起归档；保留当前 mask/TF 测试，先核查外部使用。无需为了旧链重新实现 latest-TF fallback|
|D08 SIM-R1 reducer 原型|纯 Effect 模型只有专属 fixture；IDL 名称是字符串意图，没有真实 ROS 执行 adapter|工作区已删除，沿正在进行的清理验收/提交。START/恢复/request 规范、现行 retry 边界继续保留|
|D09 12 个旧 IDL|源码退役已经在未提交 overlay 中进行|复用该批构建/CDR/符号证据，不再次安排同一清理；冻结最终源码后再判断部署闭合|
|D10 v1 Build/Select 与旧工具|至少五个旧工具仍引用；其中三个 Gazebo driver 仍被安装|先归档/迁移工具与安装声明，再删 wire。单删 IDL 会留下真实 import/client 故障|
|D11 legacy RouteProducer factory / 180 s 诊断覆写|仍被 selector 的兼容 handler 调用；“production”命名已落后于默认 O 路线|随旧 selector/G fixture 成组隔离；不能把诊断预算移植到当前整链，也不能孤立删参数|
|D12 `corridor_supergraph`|为旧第二箱 slot656 的可执行重放 CLI，有历史场景常量和 `/tmp` 默认路径|移到带输入/scene 身份的历史工具边界。不能直接换成当前 TF 重判旧 dump；也要处理 module_layout 目标约束|
|D13 `atlas.layout` / `value_estimator`|离线布局研究与未来尺寸分布 rollout；后者由 `packing_replay` 真实调用|可从生产职责隔离为 research/replay，保留数据/seed/CLI。它们不是当前生产已启用的优化；有研究用途不构成删除理由|

引用分类见 [逐文件符号线索](../evidence/architecture_evolution/20261117/references.json)
与 `probes/refs-*.txt`。这些是源码调用线索，不是运行端点 census。
特别纠正一个容易产生的结论：`handle_build_v2` **并非只有测试调用**，当前
`waypoint_generator_node` 对未进入 isolated phases 的请求仍转入该函数，包含明确
的旧 place 拒绝行为。不能因为几个编码 helper 无用就删整个服务模块。
见 [实际分流](../evidence/architecture_evolution/20261117/probes/extra-source-03.txt)。

## 看似历史包袱，当前还不能移除的四类边界

- **D14：历史 v3 judge shim。** `a32800a6` 明确修新 producer，同时保留旧
  payload 的原语义以便归档重判。新数据不再错，不代表旧档案问题不存在。
  旧 `container_inner_dimensions` 也仍有实际调用，直接重定义其 height 返回值
  会悄悄改变坐标含义。可缩小兼容边界，但需冻结版本化历史 judge。
- **D15：旧配置与 aperture fallback。** HEAD loader/launch 仍默认引用旧 example；
  工作区正在切换。不能把工作区已删配置和基线消费者混在一起，宣布 HEAD 中
  全部旧配置已经无用。先完成默认入口、资产、测试与安装的同代迁移。
- **D16：部署迁移清单。** 旧文件残留问题在增量安装中仍存在；这是应保留的
  防护，而不是因映射到旧名称就应删除的兼容代码。
- **D18：padding / envelope growth / release gap。** 某些历史数值未标定，不等于
  已证明没有作用。当前硬件/仿真 profile 明确不同，且用户已要求冻结。保持数值，
  后续逐个追踪坐标、消费者、误拒/漏拒才有调整依据。

D14 的目的可直接从 [原始命名修复](../evidence/architecture_evolution/20261117/probes/extra-diff-a32800a6.txt)
核对；本轮不改变历史 payload，也不重新验收 G、Livox 或 Atlas。

## 文档/判据也有历史包袱

D17：`docs/architecture/README.md` 的 Known deviations 自己已提示可能落后。
例如旧 cartesian planner、无 production caller 等条目，需明确是哪个 profile、
哪个 consumer 和哪个版本；不能用旧偏差表描述当前整链，也不能一键宣告
RS 缺陷全部关闭。旧 Python 自滤器的 `rospy/latest TF` 偏差应跟随其实际退役范围更新。

PF-A1 在 HEAD 仍要求仿真 backend 出现旧解析器函数名。当前工作区已修正相关
断言；这属于判据与实现拼写耦合，不是新的感知或物理失败。新的权限隔离验收仍
应通过真实输入/输出行为，不能仅靠删正则得到安全结论。
原始 [断言](../evidence/architecture_evolution/20261117/probes/extra-source-25.txt)
和 [未提交 overlay](../evidence/architecture_evolution/20261117/probes/worktree-overlay.txt)
分别保存，不改写原失败记录。

## 共同根因与可预防的退出条件

|机制|独立案例|为什么积累|最小预防|
|---|---|---|---|
|替换主消费者，没有同步关闭旧供给方|D01/D02，D03，D08|生产路径变了，private helper、原型和专属fixture仍可被安装|生产替代变更审查到“旧入口/辅助函数/测试/安装声明/迁移元数据”五个对象；已有移除审计即可，不再造一套框架|
|测试保住旧实现的名字，而非现行要求|D02 unused import，D04 wrapper，D17 PF函数名断言|测试绿掩盖未接入，或实现重构引起无意义返工|保留真实边界/序列化/拒绝行为测试；迁移测试到当前消费者后再删除壳。复用 `validation.md` 和既有 regression-closure skill|
|生产、兼容、研究、重放、部署元数据混在一个“是否使用”分类里|D05/D11/D12/D13/D16|无 import 被误判可删；有测试被误判线上已接入|清理账本分别记录调用权、动作权、安装权、历史重放权；静态线索不替代端点/进程证据|
|退出条件依赖另一代配置/部署，却只做局部文件删除|D03 module_layout，D09/D10 IDL，D15配置|源码正确仍被旧安装/默认参数/工具绊住|把清理作为成组变更；已有 production build/check_install 保持来源校验与旧模块排除，不削弱检查来清空告警|
|新问题解决后，旧数据的消费义务被误认为同时消失|D12历史TF，D14 v3 shim|用当前scene/字段含义重判旧数据，破坏可追溯性|版本化历史reader和fixture，保持原输入字节；线上依赖可减，证据保留义务继续|

这些是多个独立案例支持的维护机制，不是 24 个运行 bug 或性能瓶颈的统计。
未给出删除能提升装箱密度、规划速度或成功率的数值。

## 建议实施顺序与停止边界

1. **小函数一批：D01/D02/D03。** 只动已定位函数、无用 import 和 D03 stub，
   按 V1/V2 验证；若出现未登记消费者或迁移守卫拒绝，停止扩大删除范围。
2. **薄层/实验一批：D04–D07、D12/D13。** 先确认保留的重放、研究、错误诊断和
   外部入口，再归档。缺旧输入的案例保持 `not_evaluated`。
3. **合并既有进行中的退役：D08/D09/D15/D17。** 尊重现有 dirty 变更，不重复
   实现；最终 revision、测试输入和安装证据必须绑定同一代源码。
4. **旧 wire/profile 一批：D10/D11。** 先解决实际旧工具和冻结 G fixture；
   不以“默认路线不调用”作为删除整个兼容子系统的授权依据。

这是一份调查后的清理优先级，不是已经具备所有输入的派发计划。V4/V6/V8
明确列出缺失的 dump、最终接口闭包或行为控制；未补齐前不能声称决定完备。

## 当前工作区/安装状态及本轮验证

基线 HEAD 中有 129 个 IDL；采集时工作区缺失其中 12 个，正是已有退役工作。
本轮只读探测未在 `install-production/luggage_msgs` 中找到这 12 个生成 Python
文件，在 `luggage_msgs.pre_*` 备份下各找到一份。因此更早“生产目录仍有旧文件”
的记录不能直接代表当前磁盘状态。此观察**没有**覆盖已加载进程、typesupport、
端点注册、安装来源全量一致性，部署验收仍为 `not_evaluated`。
详见 [独立状态与哈希](../evidence/architecture_evolution/20261117/overlay_and_refs.json)。

本轮没有修改行为代码、启动 ROS/Gazebo/硬件、覆盖安装目录、删除历史证据或
运行任何清理变体。实际执行的检查是审计账本/commit/路径/证据 hash 一致性、
任务差异空白检查与全局 agent 文档契约检查，结果保存在
[verification](../evidence/architecture_evolution/20261117/verification.json)。
这些检查证明本报告及证据可核对，不证明删除后的产品正确性。

初次源码快照因 Git 中的绝对 symlink 被安全过滤器拒绝；随后新建仅含普通文件/
目录的只读分析快照并记录跳过项。六次路径探索得到“不存在”，stderr 原样保存，
没有把空输出作为无消费者证据。详见 `development_notes.json` 与命令清单。
