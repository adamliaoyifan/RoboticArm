# Retreat 开口撤离与净空决策：只读采集任务

## 目标与所有权

判断是否需要“局部撤离优先 + 开口外路径搜索回退”，以及现有后端能否复用。先解释 g4，再评估通用设计；不预设固定抬升、地图、自过滤或 IK 是根因。

| 子任务 | Owner | 依赖 | Base revision | Plan revision | 交付与验收 |
|---|---|---|---|---|---|
| RETREAT-DATA | test/claude/glm-5.3 (claude-code) | none | 7eb16ac1cd9c5629ddccecd46badb4179efa598f | 以派发 thread 的精确 plan_revision 为准（包含本文件） | 下列 D1–D8 全部有证据或明确缺失项；归档、只读差异检查、结论矩阵 |

这是独立诊断子任务，属于 PACKING-SEARCH-20261119；不重开 EVAL g4，不改历史 FAIL。源产品 b416fe72，历史冻结 7450 项；当前 HEAD 仅作本次源码基线，必须与历史运行字节区分。

## 授权、环境与停止边界

- 只读产品、测试、配置、阈值、launch、install 和历史证据。不改碰撞豁免、不减膨胀、不删真实障碍，不实施 retreat 策略。
- 可在新 evidence 目录写解析、可视化、离线 replay adapter 和结果；它们不进生产 import 路径。可运行归档输入的隔离 native 服务，无 Gazebo、无硬件控制、无新的正式 original3/seed。服务独立 ROS domain，先记录域和进程归属，不连接现有机器人服务；有冲突就停止该实验。
- 现有安装必须验证与历史 native、URDF/SRDF、mesh、配置、场景转换器字节相等。不同则用已有匹配归档环境；不可得就 not_evaluated，不用当前版本替代历史重放，不重建共享 install。
- 初始记录 HEAD、dirty 内容哈希和 diff；结束逐项对比保护集合。仅本次 docs/evidence/诊断脚本可新增，其他并发变化单列，不归因本任务。
- 资源上限：采集 4 小时 wall；native 单次 60 秒，单个矩阵最多 12 次请求（见 D6），启动/初始化分别计时。总新增证据 2 GiB，图像/派生可视化 200 MiB；优先引用已有原件及 SHA256，不复制整包。到限保留当前结果和 missing，不盲目重试。此为诊断资源上限，不是生产时延门限。

## 输入与起始步骤（固定过程）

1. 读取 INDEX、debug-evidence、architecture 的 placement_prior、placement、container_geometry、validation 中对应契约；用 agent_start.sh claim 本 thread。
2. 读取以下精确摘要，核对 manifest 后只打开所需上游/下游：
   - docs/agents/reviews/2026-11-20_0956_packing-g4-admission-review.md
   - docs/agents/reviews/2026-11-20_1000_retreat-headroom-design.md
   - docs/status/evidence/packing_native_coverage_repair/20261120/g4_review/summary.json
   - docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/claude_eval/REPORT.md
   - original3/runtime/execution/5751135176894215_2be0bfeb63e48758/（相对上一条 claude_eval）
3. 保存 commands.jsonl（argv、cwd、环境白名单、输入哈希、开始/结束、退出码、stdout/stderr）；所有 replay 命令及生成脚本先写入新 evidence，然后执行。不得仅写“运行测试”。
4. 先完成 D1–D5 的只读提取；D6 仅在输入、消费者和模型可完整绑定时执行。缺输入先列最小补采需求；本任务不自行追加现场仿真。

## 必须回答的信息

### D1 真实运行链和阶段状态

- 从 placement_waypoints → native local check → 全局连接/retiming → issued plan → suffix revalidation → 控制器，逐段列调用者、文件/行、输入输出、超时和所有权。
- entry/contact/release/retreat/return 的真实语义和边界；retreat 是 TCP 点、关节端点还是一段完整轨迹？局部后端是否已有接到舱外的连接？避免把未实现的能力当作已有接口。
- 当前生产默认 0.15+0.10m 的消费者、坐标系、覆盖配置、corridor_surface_max 实际是否传入；panel-down 约束到底是哪一个轴/允许姿态范围。
- 列 release 前持箱、release 确认、脱离、空载撤出各状态的 attached/world box、ACM 和自碰撞规则；失败恢复、暂停点和禁止释放条件。

### D2 g4 最早分歧与障碍来源

- 对照 map13 的成功 suffix 与 map321 的拒绝，记录 plan/request/geometry/scene/map/native model hash、关节起点、完整轨迹、ACM、scene diff；确认是否是同一路径和同一消费者。
- 复核 index4 未提交 release，未来 place_retreat sample181/246 的 camera_link vs placement-prior-occ-voxel-2、约 0.58–0.61mm penetration；输出 native 原始判定而不是仅外层错误码。
- 从碰撞对象逆追 O cell/列聚合、观测 stamp、相机深度/点云、TF、mask/self-filter、unknown/occupied 分类、膨胀/量化，再到规划碰撞对象。说明 0.06×0.06×0.72m 对象的高度来源。
- 区分真实邻障、持箱/机械臂自观测、列外推、过期地图、转换误差；每项给支持/反证/不可判定。没有原始观测不能用 GT 或推测补齐。
- 检查 released box 与 map 对象是否重复表示，存在是否合理，分别由谁负责；尺寸/朝向误差不能直接归因重复膨胀。

### D3 静态净空和完整扫掠几何

- 使用运行时 URDF/SRDF/mesh/collision padding、tool/contact/camera TF 和 active container hull。列 frame 和单位；floor/ceiling 是坐标，headroom 是尺寸，世界与 base 不混用。
- 对 g4 释放姿态、碰撞采样、当前 retreat 终点以及可获得的中间轨迹，列全臂各 link 在 container 中的 AABB/角点、最低/最高 Z、局部斜顶/侧壁间隙、距离 box top 的关系。
- panel-down 所需高度按真实构型计算；工具高度与整臂高度分列。对 box footprint 外的 link 不机械使用箱面顶高作为下边界。
- 输出箱体、释放/落稳位置、面板、相机、手腕、全臂、ULD 开口/斜顶、已知占据/未知区和碰撞体素的俯视/侧视/3D 图。不可重建对象用明确标记，不画伪精确填充。
- 数值区分端点裕度、离散采样最小裕度和已证明的连续保证；说明插值步长/碰撞检查分辨率。离散无碰撞不冒称数学连续证明。

### D4 开口目标与现有规划后端的能力

- 开口几何从哪来：平面、法向、边界多边形、可用区域、舱内外方向；舱外安全目标是现有关节状态/目标集还是需新增接口。
- 列现有后端是否支持关节目标、姿态目标、目标区域、多 IK seed、约束路径/waypoint、姿态放松、全臂碰撞、retiming、取消和统一 deadline。对每项给实际调用点/契约，不能仅引用库理论能力。
- 开口穿越约束加在哪里，是否需要显式 waypoint，还是现有闭合 hull + 终点就足以避免穿墙；检查 hull 墙体有没有漏建。
- 起点必须是选定 release 关节构型；TCP 同位姿的另一 IK 不可替代。列进入与撤离共用构型、释放后的接触脱离限制和是否允许旋转的契约缺口。

### D5 性能、失效传播与维护成本

- 分离 scene 转换/拷贝、IK、局部路径、全局连接、碰撞检查、时间参数化、suffix 复验、控制器运动、观测/等待。给 wall 区间与重叠，不把累计 CPU 或并发阶段相加。
- 解释 g4 index3→4 约285.6s：能归属多少、不能归属多少；规划轨迹 duration 与实际 controller interval 分列。缺 feedback 就 unknown。
- 当前 prepare/execute 剩余预算、子请求取消后是否后台继续、缓存可复用键及 map/grasp/config 变化失效条件。
- 若新增回退，哪些模块需要变化、是否扩大服务/状态接口、会增加多少候选乘积和最坏查询次数；特别检查提升放置密度是否堵住本箱撤离、重复复验是否拖慢执行、放宽姿态是否引入相机/线缆约束。
- 复核 stage=pass 但 result=execution_failed 的 capture 缺口；列最小修复接口和可行为测试的 healthy/negative 控制。本任务只提案，不修源码。

### D6 有界离线对照（能力不足如实标记）

输入对：g4 map13 与 map321 的精确场景，保持同一实际 release q、箱体、grasp、工具/模型、余量、unknown 语义和起终状态。

对每个场景执行以下最多6个 case，每 case 1次，共最多12次；随机后端 seed=0 并记录，不支持固定 seed 则注明。先重放原请求，不因不符合预想而重试：

| case | 内容 | 判定用途 |
|---|---|---|
| A | 原 retreat 轨迹直接送原验证接口 | map321 应复现同一碰撞 pair/leg；map13 以对应历史请求为准，不能强求异输入结果相同 |
| B | 原生成方式重新求解 | 区分生成和验证；单次失败仅为本次搜索未找到 |
| C | 脱离后保持姿态向开口外搜索 | 只有现有接口支持时运行；脱离距离沿现有接触契约，缺契约则 not_evaluated |
| D | 脱离后允许姿态变化到开口外搜索 | 同上；不得删除原有姿态安全约束，未授权放松项仅作待设计事项 |
| E | A 的副本中只移除被疑对象（诊断反事实） | 必须隔离、标为非生产合法场景；检验该对象是否足以解释拒绝，不能据此认定物理安全 |
| F | 原验证器的已知合法/拒绝 fixture 控制 | 每地图选一项，合计正负各1；证明 adapter 没绕过消费者，不能用自写几何判定替代 native |

对 C/D 若后端只能接受点目标：从已存在且有文档定义的舱外安全关节目标取固定首项，记录排序与选择依据；没有目标/区域接口时不临时设计目标网格或改生产规划器。将缺失项交给维护者设计。可在 evidence adapter 编排已有请求，不可伪称生产已支持。

各 case 记录 found/not_found/timeout/not_evaluated、完整轨迹、原验证结果、最小已测间隙、开口穿越点/姿态、关节路程、时间参数化时长、阶段耗时/检查数/请求次数、peak RSS（可取得时）。成功轨迹必须用原 full-arm 消费者重新验证，保留世界箱和未知区。若不能验开口穿越或完整链，标 partial，不判可用。

### D7 数据不足时的最小补采合同

逐缺项列 producer/topic/service、字段/frame/clock、consumer、现有缓存能否取、采集触发、基于当前测得延迟选择的前后窗、字节预算、重放命令、需要怎样的最小非计分现场。特别核对 RGB/depth/CameraInfo/TF 是否配对，记录最近帧实际时间差与现有15Hz时间窗语义，不以目标 pose 代替观测。缺失服务 trace 不能靠 topic 正常推断服务行为。本任务提交合同，不自行发射现场补采。

### D8 决策表

分别回答：g4 是模型/地图问题还是退路形状问题；静态 panel-down 不可容纳还是固定抬升额外要求不可满足；现有局部策略是否足够；是否需要全局回退；是否只需接通已有全局连接；哪些条件无数据。每结论标 observed/source-established/hypothesis，附原件和反证。

给出局部保持、局部多候选、开口区域全局回退三案的收益证据、性能成本、代码所有权、失败恢复和维护代价；可以建议最小方案，不实施。

## 证据矩阵与输出

输出根目录：docs/status/evidence/retreat_feasibility/20261120/claude_collect/

| 边界 | T1 | 触发 | T2/T3 | 窗口 | 格式/预算 | 重放 |
|---|---|---|---|---|---|---|
| 归档观测→O→scene | stamp/frame/hash/cell映射 | g4首个拒绝 | 原件引用、map13/321、源观测索引、转换参数 | 使用原归档现有窗口；缺失不补造 | JSON/gz，派生≤500MiB | commands.jsonl对应 extraction 命令 |
| release q→retreat/native | 模型/ACM/请求/结果/阶段时间 | 每次拒绝/超时 | 完整边界输入输出、轨迹、contact、stderr | 单次请求全生命周期，前后进程状态 | JSON/CDR/gz ≤1GiB | replay_commands.json中完整argv |
| stage→collector | stage/result/event时间 | terminal failure无refused行 | 原journal/driver/collector摘要 | 原index3到terminal及现有捕获窗 | 索引引用≤100MiB | analysis脚本命令 |

在 replay 前检查请求、模型、scene、ACM、q、轨迹或生成目标均有 hash 且可解码，否则不发请求。磁盘先估计，达到上限停止新增实验，不删失败原件。每次请求后原子写 summary 和清单再清理所属进程，严禁杀共享仿真。archive解析和诊断计时与生产耗时分开，不声称零观测开销。

交付 REPORT.md、summary.json、cases.jsonl、geometry.csv、timing.csv、commands.jsonl、replay_commands.json、manifest.sha256、图和可复现脚本。summary 每D项包含 status/evidence/missing/decision_impact。保留全部失败，原 g4及其 capture INCOMPLETE不重评分。

## 验收与收口

- D1–D8 8/8都有结果条目，所有物理/性能结论都有直接归档、source contract或离线请求证据；缺输入为 not_evaluated 并给 D7，不硬补数值。
- 输入精确身份核对；只读保护差异0；边界请求与结果100%可关联；每个实际运行case都有stdout/stderr/退出状态/输入输出/时间和哈希。
- A复现失败签名不一致要报告 blocked 原因，不能改预期；任何 C/D 找到的轨迹只有原碰撞检查和开口/终态检查均过才记 scoped feasible。
- 每case单次；不存在 N连胜可靠性门。本任务衡量可解释性和有限场景可行性，不估计单箱成功率、容量、稳定性或线上性能提升。没有有效轨迹样本就不报告平均质量；没有实际执行就不报告执行提速。
- 收集任务可在所有缺失都定位后 pass 收口，但 decision_ready=false；如关键必需原件/消费链无法核对则 blocked。报告任务完成、设计可决策、产品判定三个独立字段。
- 写 test role note，运行 git diff --check 和 scripts/check_agent_contract.sh，记录所有既有失败，不改别人文档；commit仅本任务产物，不提交共享dirty。agent_complete.sh关闭任务并回帖结果，下一步由reviews据证据确定实现范围。
