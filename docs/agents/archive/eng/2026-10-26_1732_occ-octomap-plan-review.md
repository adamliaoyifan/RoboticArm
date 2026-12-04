# 2026-10-26 -- OctoMap observer plan review before implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested plan inspection and discussion only. Reviewed frozen plan bcaa882165ac72eb94b3491ba7d6fd25b1908fa2 and dispatch 2026-10-26_1727_occ-octomap-observer-g1.md. Code base is b33dda919521ef043fa9e30b07dcc79c87f76fce. At inspection the dispatch has no Claim and git worktree registry has no designated OctoMap implementation tree. This review does not claim implementation, start tests, or resume the paused previous goal.

TODO remains O0-O9: contracts/config/grid and fixtures; independent core/package/build provenance; ULD evidence-domain/rays; persistent probability tree/dedup/order; immutable bounded snapshots and cells/surface; checkpoint/restore and explicit unsupported operations; thin standalone ROS; representative/full performance, sustained-load, stability and instrumentation qualification; final capability/semantic/performance/evidence reports. Comparison task remains dependent on both backend acceptances.

Discussion items before O0 freeze:
- Health at1Hz conflicts with strict max received gap<1s. Proposal for user discussion: independent observer health2Hz with existing<1s gate; no production lease change. Not adopted.
- Define exact pin lifecycle: two retained generations/eight handles/5sTTL, old calls safe, fusion continues, new snapshot acquisition has named resource refusal under pinned-generation pressure. Add explicit ReleaseSnapshot service or an equally explicit release contract; current ROS IDL list does not include it. Define EXACT identity fields.
- Freeze workload placement of outside .5/.9, crossing0/.5 and seeds0..9 within the36 full-performance groups; initial/cold build vs repeated cached query accounting, and first-surface T1 pairing, must be reproducible before scoring.
- Explicitly schedule O8 stability and qualify O9 instrumentation before treating expensive full O6/O7 timing as certified; written implementation step sequence currently omits O8.
- O0 must specify surface meaning/unknown mask/overhang handling, timestamp clock domain and age/reset semantics, half-space/grid/key/EPS/partial-cell convention, and persisted sidecar integrity. These are contract work, not assumed existing capabilities.

No plan requirements rewritten; decisions remain pending user discussion. No code, test, simulation, or production installation changes in this review.

## Pointers

- bcaa882165ac72eb94b3491ba7d6fd25b1908fa2:docs/plans/OCC_OCTOMAP_OBSERVER_G1_20261026.md
- docs/agents/discuss/2026-10-26_1727_occ-octomap-observer-g1.md
- docs/agents/discuss/2026-10-26_1727_occ-backend-comparison-g1.md

## Follow-up: occupancy retention and native interfaces

User asked whether an EEF-mounted camera losing visibility would expire occupancy. Checked installed /opt/ros/humble/include/octomap headers and upstream v1.9.8 OcTreeStamped.cpp. Ordinary OcTree has no elapsed-time occupancy expiry; unobserved cells retain evidence until explicit updates/deletion/reset. Free-ray evidence decreases log odds; absence of a point or occlusion alone is not free evidence. OcTreeStamped exposes explicit degradeOutdatedNodes(time_thres); upstream implementation applies a miss to occupied leaves older than the threshold when called, rather than an automatic background deletion timer. Existing plan section5 already forbids default temporal decay. Snapshot TTL5s and max_age1000ms are access/freshness policies, not tree-cell expiration. Camera-unseen box interiors remain unknown unless independently observed; this observer cannot infer a solid committed-box volume.

Native API categories reviewed: insertPointCloud/insertRay/updateNode, search/isNodeOccupied/getOccupancy, computeRayKeys/castRay, leaf/BBX iteration, probability thresholds/clamps, change detection, prune/expand, full-probability write/read versus maximum-likelihood binary output, explicit clear/deleteNode. Versioned immutable snapshots, ULD chamfer filtering, surface semantics, stamped TF adaptation and business capabilities remain adapter/observer responsibilities. No implementation, tests or plan amendments made.

Sources: https://octomap.github.io/octomap/doc/classoctomap_1_1OcTree.html ; https://octomap.github.io/octomap/doc/OccupancyOcTreeBase_8hxx_source.html ; https://raw.githubusercontent.com/OctoMap/octomap/v1.9.8/octomap/src/OcTreeStamped.cpp .

## Follow-up: ULD-fixed coordinates

Verified installed OccupancyOcTreeBase.h insertPointCloud overloads and official API: callers may supply endpoints and sensor_origin already in one fixed reference frame, or supply a rigid pose transforming both. The planned map frame can therefore remain container_link while the EEF camera moves. Front adapter must transform both endpoints and the actual sensor origin using acquisition-time T_ULD_sensor, exactly once; merely changing frame_id or using ULD origin for every scan produces incorrect rays. Same frame/resolution alone does not ensure legacy grid alignment: the registered grid origin/key translation, partial cells and boundary convention remain O0 work. Domain filtering applies to hit/free evidence, retaining legal interior ray segments even when endpoints lie outside. No plan/code change or execution initiated.


## Reply -- eng/codex -- 2026-10-26 17:50 -- codex/gpt-6

用户补充的职责裁定：D555有效测量范围过滤放在点云预处理，不放在OctoMap。按用户给定0.52m--6m记录为可配置输入范围，不将该数值描述为经验证的全范围精度保证。预处理输出有效点、真实sensor origin、原采集stamp及坐标变换证据；observer不再叠加D555专用min/max range过滤。ULD XY/Z/倒角域限制仍由observer的域策略执行，与传感器量程过滤分开。

量程过滤掉的点不产生occupied或free更新，也不截断成近/远边界命中。对有效测量，端点位于ULD外但射线穿过ULD内部的free证据合同仍成立。空帧不能刷新有效观测新鲜度。

待O0明确：0.52--6m的判据是相机光学轴深度Z，还是从相机origin到点的欧氏射线长度；用户当前明确了过滤模块及数值，尚未指定此度量，不能静默混用。此记录是用户讨论增量，不改写冻结计划，不构成实现Claim或测试启动。


## Reply -- eng/codex -- 2026-10-26 -- codex/gpt-6

用户已明确并冻结此前待定的距离度量：D555点云预处理按相机光学轴深度Z过滤，不按欧氏距离||p-origin||。默认有效区间0.52<=Z<=6.0m，两端参数可配置；该范围不是全范围精度保证。过滤在原始光学系进行，不能使用变换后的ULD z。

处理顺序：原始深度/点云（光学系） -> 可配置Z过滤 -> 同采集时刻将存活点与真实相机原点变换至ULD -> ULD域约束 -> OctoMap增量更新。

被Z过滤的点不生成occupied、不生成free、不截断到6m伪造命中；已有地图不因过滤清除。存活点的射线沿真实origin到真实端点计算。OctoMap原生欧氏maxrange必须禁用（采用其无限制设置）；禁止把Z上限转交maxrange或再按欧氏距离二次过滤。Observer只负责ULD XY/Z/倒角域约束，不负责D555专用量程。有效射线的域外端点不得制造ULD边界occupied，合法内部free段按既定域合同保留。

O0/测试应增加：在相同光学Z而不同离轴角下保持相同量程判定；Z<0.52即使欧氏距离>=0.52仍拒绝；Z<=6且欧氏距离>6的有效离轴点保留；相机旋转后仍按原光学Z而非ULD z判定；全部被滤掉的输入零地图更新、不刷新有效观测age；原生maxrange关闭的行为测试验证真实端点及free段，无6m球面截断。

用户引用D555 Datasheet v1.1区分Min-Z约52cm与Ideal Range60cm--6m；本记录据用户明确需求登记处理合同，未声称本轮独立核验数据手册或精度。此条取代17:50 Reply中的度量待定项。无实现Claim、代码修改、仿真或测试启动；冻结计划原文未重写，实施合同须纳入此用户增量。


## Reply -- eng/codex -- 2026-10-26T18:13:38+08:00 -- codex/gpt-6

按用户“先总结上述讨论，并落实到计划中”完成文档修订。版本条目：plan_revision `bcaa882165ac72eb94b3491ba7d6fd25b1908fa2` -> `d7af0b70fc92c30dcde50e5386f935d36447e1f8`，文件 `docs/plans/OCC_OCTOMAP_OBSERVER_G1_20261026.md`；code base仍为`b33dda919521ef043fa9e30b07dcc79c87f76fce`。更新时线程无Claim，保持generation=1，原Post保留为历史；以后读取新计划SHA，不从文档提交建立产品代码树。

已落实：OCC专用光学Z预处理（默认闭区间0.52--6m，depth_z参数）；同stamp转换存活点和真实相机原点到ULD且只转换一次；observer仅做域限制；禁用原生欧氏maxrange；被滤点零hit/free、全滤空帧不刷新地图/观测版本；无缺测衰减，TTL/age不清图。明确不可变DTO、唯一配置入口和变换/地图写权限，不修改共享pick输入。追加边界/离轴/旋转/空帧/遮挡行为门、原光学输入与mask证据、完整预处理计时，并补回步骤中的O8。

第12节保留O0未冻结项：health频率矛盾、handle释放与压力、surface语义、完整性能矩阵及O9资格顺序。未擅自采纳之前的设计建议，受影响实现/评分前须冻结相应合同。本轮仅计划和文件协调更新；未Claim实现、未启动测试或仿真。校验：计划git diff --check通过，提交仅一个计划文件，工作树干净；这不代表O0--O9已通过。独立比较任务及G4计划版本不变。
