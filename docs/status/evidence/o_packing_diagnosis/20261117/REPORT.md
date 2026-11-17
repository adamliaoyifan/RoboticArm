# O/RGB-D 三箱装箱质量诊断（策略修改前复核）

- status: diagnosis_complete_with_not_evaluated_items
- date: 2026-11-17
- scope: 仅第一阶段；未改变放置策略、运动策略或安全余量
- source_run: `docs/status/evidence/current_three_box_acceptance/20261117/three_box_gpu`
- source_revision: `cb3513fd8e810dbc5d20a03b1b2e6148841acae5`，运行时 dirty 条目 101 个
- source_archive_sha256: `aa8bd7b676cd909ede2dfe5d51bae2de9365489308a5d8f2525280baeed44436`
- input_profile_sha256: `6c005a9c81e99f1e64e8caf62aa67819a1e3270d6bde5af231cf6c3cd2fa649c`
- samples: 3 个历史箱例，各 1 次实际运行；本轮新增 live/scored 案例 0

## 1. 可直接支持的结论

1. **首箱居中的直接机制是候选前缀与包络准入的组合。** 当时 7425 个表面列全部为 `initial_empty/free`，未知列为 0，不存在地图裁剪把深区排除的证据。前四个候选共 16 个绑定接触分支全部在释放包络越界阶段被拒绝，尚未进入 native IK/路线搜索；随后优先保留的中心候选被采用。完整池中仍有更深的名义候选。用实际采用的同一实测抓取重放，9654 个底层目标通过释放几何准入，包括 `c053_003_f1_h0`，中心 `[0.495,-0.675,0.653579]`、深度 1.24 m、实际池顺序 211；它未被搜索。**这证明候选机会偏置，不证明该深位姿有完整运动路线。**
2. **第三箱不是“底层已满”。** 名义池有 818 个底层有向候选，只对其中 4 个目标做了接触/包络检查；8 个分支越界、6 个分支撞 O 占据，之后第 5 个目标（上层）成功。其余 814 个底层候选在采用上层前没有进入接触或运动搜索。300 s 准备预算未耗尽，实际准备 61.140 s；提前成功与预算耗尽必须分开记录。
3. **也不能承诺仅改排序就能让第三箱落到底层。** 在原 O 快照上固定第三箱实际采用的同一实测抓取、原包络、原释放间隙及原 O 余量，重放全部 818 个名义底层候选：519 个包络越界、299 个包络撞占据、0 个通过。这是一个抓取在有限格点上的几何结论；其他合法抓取、非格点位置与完整运动路线均未穷举。已形成的居中布局和现有包络/障碍表示共同压缩了后续机会，尚不能分解为某个安全参数“过大”。
4. **第三箱约 453 s 不能归因成感知或地图等待 453 s。** 签发的 carry 轨迹本身为 231.788 s，记录的该执行阶段为 241.192 ROS s；第六关节原始路径累计行程 24.497 rad，最长一段耗时 44.016 s、其中第六关节变化 7.371 rad。整链认证通过，不能在执行时直接 wrap 关节角。它解释了一个明确的大项；为何没有找到更短合法连接、以及精确墙钟执行分账，仍有下述覆盖限制。

## 2. 来源绑定与真实生产链

构建回执 `build_receipt.json` 为通过，`concurrent_changes=[]`。源码归档有 1984 个文件，其中 1965 个在构建回执 `source_after` 中且逐一同哈希；19 个 production runner 脚本只有运行归档绑定，未冒充构建回执覆盖。首次检查时所有归档文件均与工作区相同。本次补采集后有 4 个差异（2 个诊断实现、2 个测试），完整列表见 [statistics.json](statistics.json)；历史重放始终导入归档版本，未使用这些新改动。重放依赖及 O bridge 的归档哈希匹配见 [replay_dependencies.json](replay_dependencies.json)。

核验了 **6506 个 driver、prepare、execution 边界文件**的原始大小/哈希和已有压缩哈希。源码绑定全表见 [source_binding.json](source_binding.json)。原始输入保留在原 evidence 路径；本目录保存逐箱派生数据与明确的回指，不复制大型 bag。

实际入口：`joint_operation_sim_driver` → `/joint_operation/prepare` → `JointOperationPrepareNode._placements` → `placement_prior.requests.enumerate_placements` → `placement_query/SelectedPoseAdmission` → 名义几何排序与有向多样性保留 → `group_placement_positions/placement_stream/interleave_candidate_streams` → 实测有向接触、冻结包络、`BoundPlacementAdmission` → native 局部路径 → 开口 IK/全局连接 → 整链认证 → 签发 → `/joint_operation/execute` → 实际附着/释放复验、放后观测与 O 更新。

三箱请求均为 `placement_task_mode=''`、`slots=[]`、`candidate_limit=8`、`budget_s=300`，没有 floor/stack 任务覆盖。配置为 O observer + RGB-D，G packing 节点关闭，prior sidecar 关闭；现有 Atlas 仅作为路线提示，未重新验收它。生产入口不是旧 `bin_packer_node`。

归档接入点：

- `joint_operation/prepare_node.py:383`：实际 `_placements`，`proposal_pool=True`。
- `placement_prior/requests.py:94`：先选最多 8 个 preferred，再拼上其余候选，并未把完整池永久截成 8 个。
- `luggage_packing/placement_solver.py:806`：每朝向的深位、内区、浅位保留，然后只对保留集合恢复排序。第三箱 0/180° 没有名义底层候选，因此这两朝向的 preferred 已是上层；preferred 整体在其余底层前。
- `joint_operation/placement_batches.py:35`：构造 pending 迭代器时先遍历全部池；trace 中 2743/1151/505 个 batch 不是数千次路径搜索。
- `joint_operation/preparation.py:146`：构造绑定候选/场景后才做释放包络准入；场景构造本身占用显著准备时间。
- `joint_operation/planner.py:355`：首个完整通过的方案即返回，不比较后续所有候选或所有可行路径的执行时长。

所有路径均指归档内 `src/luggage_planning/luggage_planning/`，`luggage_packing` 条目除外。当前同名文件的行为差异已逐项绑定。

## 3. 逐箱身份、采用目标与候选账

坐标为 container **绝对**坐标；`floor_z_container=0.53`、`ceiling_z_container=2.01`，内部尺寸为 `[1.49,1.97,1.48]`。世界中的 container 来自归档活动 scene：`[-1.5,0.6,0]`、yaw 3.1416；没有将 world 当作 base，也没有把 base 下约 -1.059 m 的部署变换当成 world 坐标。solver 的支撑层高度仍为 floor-relative。

| 箱 | 请求 | O revision（准备→执行结束） | 采用目标 | 中心 X,Y,Z（m，container absolute） | 支撑比 |
|---|---|---|---|---|---|
| 1 | observed-1794899500615815462 | 1 → 138 | `c025_040_f0_h0` | 0.005, -0.005, 0.653579 | 1.000000 |
| 2 | observed-1794899713127704472 | 143 → 256 | `c025_015_f0_h0` | 0.005, -0.495, 0.653566 | 1.000000 |
| 3 | observed-1794899986364469703 | 260 → 660 | `c034_040_f0_h0` | 0.185, 0.005, 0.913571 | 0.603414 |

各请求、候选、世界目标、签发 plan digest、execute goal 和执行成功结果全部对齐；完整 SHA256 在 [statistics.json](statistics.json)。释放中心比预测落稳中心高 **原有 0.05 m**。第三箱底面在绝对 Z=0.79 m，即 floor-relative 0.26 m；支撑比 0.603414 通过原 0.6 阈值，不代表已完成新的稳定性认证。

下表生成/名义准入数量来自冻结内核的确定性重放；真实接触尝试及分支拒绝来自原 trace，二者不混称历史日志。一个“候选”是带有向朝向的 slot，多个接触/路线分支可属于同一 slot。

| 箱 | 生成（重放） | 名义通过（底层/上层） | 实际尝试目标 | 释放准入分支 | 越界分支 | 占据分支 | 采用 | 采用前未尝试 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 17064 | 10972 (10972/0) | 5 | 17 | 16 | 0 | 1 | 10967 |
| 2 | 16812 | 4602 (4058/544) | 7 | 23 | 14 | 8 | 1 | 4595 |
| 3 | 16812 | 2018 (818/1200) | 5 | 15 | 8 | 6 | 1 | 2013 |

名义拒绝重放：箱1 `outside_hull=6092`；箱2 `outside_hull=4574, insufficient_support=7636`；箱3 `outside_hull=4254, insufficient_support=10540`。该次生成结果的未知拒绝为 0；不能据此断言其他地图不会有未知区域。每箱总数均满足生成 = 名义拒绝 + 名义通过；名义通过 = 已尝试 + 未尝试；已尝试 = 释放准入未通过目标 + 采用目标。所有未尝试条目都标为 `not_attempted_before_adoption`，没有记成不可达或预算耗尽。排序保留没有永久删除名义通过项（每箱均为 0 个）；问题在 preferred 与剩余池的先后。实际接触提议分别检查 18/26/18 次，通过 18/24/16 次；质量接受也是 18/24/16，而真正做释放准入的为 17/23/15，均有 1 个已通过质量的接触因首个完整方案被采用而未继续检查。它们不是额外的放置目标。

深区宽度逐箱为 0.496773/0.495523/0.495961 m，是各箱实测两种水平朝向的较大纵深投影，整次决策共用。区域从 X=+0.745 的深端向开口划分。**这只是诊断分类**：原策略按精确 depth 排序，还没有按这套区宽实施“区内紧凑优先”。逐箱候选 JSON 给出层、floor-relative 支撑高、深区、朝向、preferred 归属、池顺序和最终去向。

| 箱 | 开口 IK 回包/无解 | 连接回包/DEADLINE | 局部路径请求/整体失败 | 整链认证/拒绝 |
|---|---:|---:|---:|---:|
| 1 | 75 / 30 | 14 / 2 | 1 / 0 | 2 / 1 |
| 2 | 36 / 9 | 20 / 7 | 1 / 0 | 1 / 0 |
| 3 | 91 / 49 | 8 / 2 | 1 / 0 | 1 / 0 |

这些是分支/服务统计，不能与目标数相加。三箱各只有 1 个绑定抓取进入 native 候选搜索。局部路径内部有 IK/碰撞失败分支，原 diagnostics 全部在 `boxN_native_events.json` 中；第一箱首条整链路线因 carry 的 `airport_container_real/pickup_box` 碰撞（sample 761）被拒绝，第二条通过。第三箱的底层没有进入 native 搜索，不能把上层开口 IK 失败回填到底层。

## 4. 贴邻、包络和额外余量

[箱1叠图](box1.png)、[箱2叠图](box2.png)、[箱3叠图](box3.png) 每张包含相关拒绝和采用目标的 XY、XZ 对照。蓝色是当前箱实测几何在预测目标/释放/落稳位姿的转换，红色是冻结保守包络；底图是原始 O 占据/未知体素和 ULD 边界。绿色包含有出处的 initial-empty 授权，不能读成每个位置已被相机观测。没有用目标位姿替换占据。55 个实际释放准入分支的包络均由记录的实测接触重建，geometry digest 与原 trace 一致。

| 来源 | 坐标/语义 | 消费者 | 本轮核对 |
|---|---|---|---|
| nominal side gap 0 | container；名义尺寸，无强加侧间隙 | shared placement query | 本身允许侧接触，仍必须无穿透 |
| W/D/H growth 0.10、yaw ±5°、tool XY position 0、away error 0.005 m | attachment 所有者；实测接触工具坐标；高度增长按接触轴语义计算 | `build_envelope/freeze_geometry` | 每个实际接触计算一次，消费者不再增长 |
| release gap 0.05 m | container +Z；不是尺寸增长 | `placement_waypoints`、release admission | 与预测落稳中心明确分开 |
| O collision margin XYZ 0.05 m | O 表示的占据障碍，container | private scene 和同源 `KnownFreeVolume.oriented_box` | 每条检查路径对占据表示施加一次；未知区域不膨胀成“已知” |
| centered payload AABB + O margin | 仅排序提示 | `rank_payload_clearance` | 已膨胀的 scene boxes 不再加这项 O padding；提示不拒绝目标 |
| place approach / extra retreat | 现有 0.15/0.10 m 运动距离 | waypoint generator | 不是侧间隙，未修改 |
| support ratio 0.6 | 当前 native 连续足迹支撑 | selected-pose predicate | 未替换为 0.85 等新阈值 |

首箱第一条越界分支的保守角点 X 上界 0.767656 > ULD 0.745，Y 下界 -1.019249 < -0.985；名义箱合法不代表实际载箱包络合法。箱3贴邻底层候选 `c051_037_f1_h0` 的名义左侧离首箱预测右侧约 0.0266 m，但还要通过冻结包络和已有 O 障碍余量。这个距离是诊断结果，**不是新的放置间隙要求**。

在已核对的这条生产链中没有发现把同一冻结包络再增长、或把同一 O 表示在同一检查中重复 padding 的证据。测量不确定性包络与障碍余量会共同降低紧邻可用空间，但不能仅因两者同时存在就称为重复膨胀。本轮没有降低任何值。

## 5. 时间账单

墙钟总时长 **1040.997 s**。同一 host monotonic 时钟下，外层 readiness 7.622 s、driver 1008.239 s；两者区间并集 1015.861 s，剩余 **25.137 s** 为尚未细分的启动/收尾/采集/拆栈等外围时间，不能全算启动。driver 内已命名阶段并集 **1004.457 s**，未归属 **3.782 s**。返回抓取区分别 28.171/40.880 s；三次生成箱体分别 2.646/2.572/2.568 s。图见 [墙钟阶段图](wall_timeline.png)。

下表单位为 host 秒。准备内部列是原 trace 的作用域计时，**嵌套项不横向相加**；特别是开口 IK 位于 carry connection 内，地图 finalization 又嵌套自己的读图和重新认证。逐 RPC 的主机区间在 native events 中，工具按并集计量，未用它们重复加到准备总时长。

| 箱 | 准备总 | 读图 | 候选计算 | 绑定候选/场景构造 | native 局部路径 | carry 连接 | 整链认证 | 执行总 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 46.321 | 0.311 | 1.994 | 19.531 | 0.175 | 16.156 | 1.740 | 134.840 |
| 2 | 89.383 | 0.309 | 1.593 | 35.381 | 0.327 | 43.609 | 0.995 | 139.702 |
| 3 | 61.140 | 0.289 | 1.448 | 30.120 | 0.404 | 19.701 | 2.161 | 452.690 |

准备中另有 align connection 0.235/0.269/0.325 s，最终地图重新认证作用域 0.705/0.619/0.678 s。native 服务区间并集分别 16.881/43.798/20.566 s；它们已经包含在准备总时长中。局部服务内部 IK 与碰撞工作有计数但缺独立 host 区间，不把整个 local 服务耗时冒充纯 IK 时间。

第三箱执行的 ROS 时间证据：

- 执行 checkpoint 从 554.148 开始；carry 阶段 635.059 → 876.251，241.192 ROS s。
- carry 计划 231.788 s；六段计划总时长约 259.648 s。[原始关节角轨迹图](carry_paths.png) 保存了 winding，不把 ±2π 视为可随意改写的执行等价。
- 附着确认/等待 0.518 + 8.234 ROS s；附着后 suffix 复验 7.327 ROS s。
- place-release 两次 `CURRENT_SOURCE_REFUSED` 均未向控制器提交，随后第 3 次提交成功；释放后的 retreat barrier 也因 source 不再 current 复验 1 次后通过。不能把这些拒绝记成机械臂执行失败。
- 释放确认/等待 0.526 + 2.196 ROS s；释放后退避复验作用域 11.105 ROS s。
- 放后阶段从 926.530 开始，最终采用地图最后积分时间 999.769，故到该次成功积分至少又经历 73.239 ROS s。这不是纯观测等待：其中含视角准备、动作、校验和采集。
- 三箱放后各实际完成 1 个视角（03/04/01），验证覆盖率 0.931111/0.856842/0.901053；现有最多 3 次动作额度未被自动扩大。覆盖衡量的是当前箱验证，未证明下一箱决策覆盖最优。

**执行精确墙钟分账 `not_evaluated`**：原 execution manifest 没有每条边界的 host monotonic 时间。ROS 时间不能假设与墙钟 1:1，不能用文件 mtime 或相减凑成 452.690 s。已明确解释一个长 carry 大项，其余机械臂运动、等待、地图收敛和重试的精确墙钟份额需新采集后才能核对。

## 6. 未评估项与已补采集能力

| 项目 | 状态与缺少内容 | 处理 |
|---|---|---|
| 未尝试的深位/底层完整可达性 | `not_evaluated`；没有这些目标的 native 请求/路径 | 保留候选、地图与实测抓取；复核后才选择一个必要案例，绝不报告它们不可达 |
| 第三箱其他接触/连续位置是否能落底层 | `not_evaluated`；单一实际抓取的格点 sweep 不是完备搜索 | 复核原总预算中的续搜方案，先定义最小输入与停止条件 |
| 453 s 精确墙钟执行分账 | `not_evaluated`；缺历史 host 边界时间 | 已补 `StageTimings.timing_interval` 和 execution manifest 的 boundary/write monotonic_ns；57 项离线测试通过 |
| 原实测吸取域的像素级重新估计 | `not_evaluated`；该 run 未启用 selected suction-input capture，结束时 bag 不足以替代初始逐箱输入 | 后续需要时用已有 `--capture-suction-inputs`；本轮没有重跑或修改感知结论 |
| 放后视角对下一箱候选空间的收益 | `not_evaluated`；当前只验证本箱覆盖 | 后续优先在既有最多三个视角中重选，不新增动作 |
| 容量提升、成功率提升、长期底层利用率 | `not_evaluated`；只有三个历史箱例 | 不外推成功率/容量，不运行未经复核的长序列 |

本次 trace 修改只增加诊断数据，不改 ROS IDL、预算、候选顺序、目标或动作。旧日志不能被补写成“已有新时间戳”。当前 installed production 未因本轮修改重建；以后 live 复现前必须重建、启动预演、冻结新版本并记录 capture-health。

## 7. 供用户复核的修改清单与实验边界

以下尚未实施，也尚未冻结收益门限：

1. 统一实际入口的完整池优先级，避免 preferred 中的中心/上层先于剩余低层或同区更紧凑候选；用当前实测宽度实施深区划分。实测包络合法性可辅助选择代表，但不把它当路线证明。
2. 将已有总准备预算内的底层续搜与合法上层回退显式化；采用上层时记录“底层搜索未完成”。具体分配在复核后确定，不扩大总预算，不称“底层已满”。
3. 评估在构造重型 native 场景之前完成等价的几何绑定/准入，以减少已知几何拒绝分支的重复准备工作；必须用相同输入逐一核对 verdict、geometry digest 和后续 native 权限。
4. 若优化 carry 搜索，只能在签发前生成并认证路径/绕转分支；本轮没有证据允许 wrap 已签发轨迹，也不预设新的生产时延门限。
5. 放后视角兼顾验证与实测决策覆盖；任何可见性预测只用于选视角，不更新地图；不接未来尺寸分布或研究 UPPER-PRIOR。

复核后才定义并冻结：三箱生产链回归、十箱同初始场景/相同箱序对照、之后的明确停止或箱数上限；密度先行、同步测时；未来箱序仅评测持有。停止原因必须区分观测不足、预算耗尽、执行故障、限定范围无解和箱数上限，不能都叫 ULD 满。任何需要新 live 案例的诊断应先定义 T1/T2 边界、必要输入和大小预算，再预演并冻结；本轮没有消费新 scored 案例。

## 8. 可复核产物与验证

- `statistics.json`：三箱身份、采用目标、层/区/朝向分布、外层区间核对及嵌套计时。
- `boxN_candidates.json`：全部生成目标与互斥去向；`replayed_nominal_reject` 明确是重放结果。
- `boxN_admissions.json`：实际接触分支、失败原因、geometry digest、原 margin、精确角点与工具关系。
- `boxN_native_events.json`：实际 native 请求/回复配对、主机区间、IK/局部路径诊断与逐腿认证拒绝。
- `boxN_floor_same_grasp.json`：固定真实采用抓取的额外几何重放；不是运动实验。
- `boxN_surface.json`、`boxN_volume.npz`、`boxN_trace.json`、`boxN_execution.json`：原图与轻量原事件的诊断派生。
- `tests.log`：57 passed；测试涵盖嵌套区间、异常、压缩/原始哈希、执行 evidence cap 及现有准备/执行合同。
- `replay.log`：三箱 pool 数量和实际前缀完全复现；目标坐标/朝向转换、plan/execute digest、执行最终地图 revision 均断言对齐；未新建 ROS node 或仿真。

原始失败服务输入/输出仍由逐条 SHA256 回指原 `runtime/prepare/boundaries.jsonl` 与 execution manifest。报告保留了无法判定项；不把缺证据补成根因或优化收益。
