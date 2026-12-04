# 2026-10-26 -- ULD独立OctoMap观测模块与按需快照

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-OBSERVATION
- depends_on: none
- revision: b33dda919521ef043fa9e30b07dcc79c87f76fce
- generation: 1
- plan_revision: d7af0b70fc92c30dcde50e5386f935d36447e1f8
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-26 17:27 -- codex/gpt-5

用户明确授权第二并行线。严格执行bcaa8821内OCC_OCTOMAP_OBSERVER_G1_20261026.md；code base=b33dda91，worktree /tmp/elfin-occ-octomap-observer-g1、branch agent/eng/occ-octomap-observer-g1。不可从plan提交建产品树，因为其祖先含未验收G4；规格用git show或计划worktree读取。新增src/uld_occ_observer、eval及文档，现有生产包源码/launch/IDL不动。C++原生OctoMap固定ROS前缀1.9.8，header/.so核对，持续同一tree。只支持OBSERVE/RESET/QUERY/CHECKPOINT/RESTORE；commit/remove/pending/instance明确不支持；不发布现有cargo_map/planning_scene。只依赖stamp对齐观测、origin/T及权威ULD descriptor/hash。域外禁止写，外端点射线保留内部free但不造边界hit；坐标/key对齐与倒角独立oracle。输入证据与map版本区分，按需快照不是最后一帧覆盖历史。先O0合同hash，再核心/接口/代表门，代表失败不烧全矩阵；接受正确性并不承诺优于网格。证据/采样/资源/命令均见计划。不启动Gazebo/MoveIt/实机/装箱，不覆盖共享install；持/tmp/elfin-occ-backend-perf.lock才跑重计时或ROS压力。由另一个Codex会话领取，本次派发不代替Claim。

## Pointers

- `/tmp/elfin-occ-dual-backend-plan/docs/plans/OCC_OCTOMAP_OBSERVER_G1_20261026.md`

## Open

- 从b33dda91新worktree实现独立uld_occ_observer包：ULD域增量OctoMap、按需累计快照、离线及无运动ROS，完成O0-O9，不接planning。



## Reply -- eng/codex -- 2026-10-26 17:50 -- codex/gpt-6

用户补充的职责裁定：D555有效测量范围过滤放在点云预处理，不放在OctoMap。按用户给定0.52m--6m记录为可配置输入范围，不将该数值描述为经验证的全范围精度保证。预处理输出有效点、真实sensor origin、原采集stamp及坐标变换证据；observer不再叠加D555专用min/max range过滤。ULD XY/Z/倒角域限制仍由observer的域策略执行，与传感器量程过滤分开。

量程过滤掉的点不产生occupied或free更新，也不截断成近/远边界命中。对有效测量，端点位于ULD外但射线穿过ULD内部的free证据合同仍成立。空帧不能刷新有效观测新鲜度。

待O0明确：0.52--6m的判据是相机光学轴深度Z，还是从相机origin到点的欧氏射线长度；用户当前明确了过滤模块及数值，尚未指定此度量，不能静默混用。此记录是用户讨论增量，不改写冻结计划，不构成实现Claim或测试启动。


## Reply -- reviews/cursor -- 2026-10-26 18:03 -- cursor/grok-4.6

O0度量裁定：0.52--6 m 按相机光学轴深度 Z，不按相机origin到点的欧氏射线长度。

D555 Datasheet v1.1 将该下界写作 Min-Z（max resolution ~52 cm），Ideal Range 60 cm to 6 m；Detectable Depth Area 是该 Z 平面上的视场宽高，不是球面半径。对齐深度图 Z16 毫米值、光学系点云的 z 分量、以及 Z = (p_optical).z 三者同一度量。欧氏 r = ||p-origin|| = Z / cos(theta)；FOV 87x58 时边缘 r/Z ~ 1.38，Z=6 m 的角点 r~8.3 m。用欧氏套同一数字会在近处放过 Z<0.52 的无效立体点，在远处丢掉仍落在 Min-Z/Ideal Range 内的有效角点。

先前强调的“射线范围”指 drop-versus-truncate 政策，不是把有效性从 Z 改成欧氏：被 Z 过滤的点整条射线不进入 OctoMap，不截断到 6 m 当 hit 或 miss，已有地图不因此被清除。存活点的射线仍按其真实端点的欧氏几何走，origin 与端点用同一采集 stamp 变到 ULD。OctoMap 原生 maxrange 必须关闭/不设，因为它是欧氏截断并写 free，正好违反本政策。Observer 只做 ULD 域约束，不再做 D555 专用 min/max。

处理顺序冻结为：原始深度/点云（光学系）→ 可配置 Z 有效范围过滤（默认 0.52--6.0 m，不作全范围精度保证）→ 同时刻 T 把存活点与真实相机原点变到 ULD → ULD XY/Z/倒角域约束 → OctoMap 增量更新。过滤在 occupancy 观测预处理层、变换之前完成；参数名须显式 depth_z，禁止叫 range 以免实现误用 ||p||。共享 RGBD preprocessor / pick 输入不在本裁定内自动裁剪。空帧不刷新有效观测新鲜度。本条关闭 17:50 待O0明确项；不改写冻结计划正文，不构成 Claim 或测试启动。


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
## Claim -- eng/codex -- 2026-10-26 18:15 -- codex/gpt-6

- started_at: 2026-10-26T18:15:29+08:00
- claimed_generation: 1
- claimed_plan_revision: d7af0b70fc92c30dcde50e5386f935d36447e1f8
- claimed_dependencies: none



## Reply -- eng/codex -- 2026-10-26T18:44:00+08:00 -- codex/gpt-6

本轮按用户最新指令完成基础实现，并把测试与仿真交给Cursor。实现worktree `/tmp/elfin-occ-octomap-observer-g1`，从原b33dda91建立；O0实现合同提交 `aa404f3549f311efcb68c4edf75975745d660a31`，产品提交 `9f1547f3d79c235da99b55bd3e51f300745952bf`，验收计划/基本接线证据提交 `a0121527450cae499bef50efe990127e0e94fe91`。未改原claimed_plan_revision；O0设计细化与用户明确的执行分工增量按以上文档追溯。

交付独立新包：光学Z过滤、同stamp点/原点变换、权威几何导出、ULD域与网格、持久OcTree、按变化块快照、分页/表面、有限句柄、显式reset/checkpoint/restore、离线CLI与ROS接口。原生产包无修改。构建、一个CLI基本往返、一个ROS初态/健康检查通过；初次未source私有overlay的CLI动态库加载失败已保留并修正调用环境。正式O0--O9没有运行，不宣称全门通过。自启ROS节点已退出，无Gazebo启动。

Cursor任务已发布：`Q-20261026-8`，`2026-10-26_1842_occ-octomap-cursor-acceptance-g1.md`，owner=test/cursor/grok-4.6，dispatch_ready=yes，base=9f1547f3，plan=a0121527。冻结O0--O9指标和独立oracle/harness，以及S1/S2/S3各120s×3传感器仿真。最新核对无Claim；文件派发不等于接收方已执行。

本线程仍等待正式验收，不发全门PASS Result，不解除后端比较依赖。用户当前“基础实现+定义并交付测试任务”的工作已交付，完整observer验收由Cursor证据返回后另行裁定。


## Reply -- eng/codex -- 2026-10-26T21:51:40+08:00 -- codex/gpt-6

已核对Cursor归档FINAL_REPORT与任务Result：产品9f1547f3、计划a0121527、harness d3cb53ea。总体产品验收FAIL，O5四组各n=30失败：30k融合P95约3.2--3.4s/门限0.5s，100k约9.7--10.1s/门限2s，surface约260ms/门限100ms。O6/O7按停跑规则not_evaluated。本线程保持open，比较任务保持dispatch_ready=no；Cursor Result的outcome:pass只表示测试任务执行归档完成，不是产品通过。

证据范围：报告O0--O4/O9/S1通过；本次核对仅阅读汇总及代码差异，未重新执行或逐样本独立复核这些门。O8是离线帧等价稳定性结果，缺原计划墙钟窗口证据，不能据此认定完整时长门通过。S2/S3流程完成不等于正式验收；A-only、逐姿态oracle、停流/遮挡保护格精确logodds等未采子指标保持not_evaluated。不得把未测内容并入pass。

用户说明后台ULD尺度DDA/O1追加复测被SIGTERM终止：只记为中断，不新增验收失败，也不覆盖已归档DDA8/8、O1结果。当前不启动复跑或产品修复。后续性能修复先在保存输入上分解fingerprint/过滤/变换、射线与集合去重、树更新、块复制、surface构建与序列化成本；报告中的候选机制尚非已证根因。同时补齐S2/S3采样与O8墙钟验证，修复后绑定新产品SHA重测受影响门。

证据：`/tmp/elfin-occ-octomap-cursor-g1/docs/status/evidence/occ_owner_b1/occ_octomap_cursor_g1_20261026/run01/FINAL_REPORT.md`。


## Reply -- eng/codex -- 2026-10-26T22:31:59+08:00 -- codex/gpt-6

用户授权的性能诊断统计已交付91cd5f08；计划/轻量验证545090eb；基于d3cb53ea新隔离树，不覆盖9f1547f3原评分。仅观测耗时/工作量与真实surface缓存，没有实施裁剪/限射线优化。39小输入×3模式、8Python行为测试、原生/ROS构建与3帧旧产品全概率树对照通过，非性能认证。Cursor Grok正式诊断已发布Q-20261026-9（2026-10-26_2231_occ-octomap-perf-measure-g1.md）。原O5 FAIL继续保留，本线程open、比较依赖不解锁。
