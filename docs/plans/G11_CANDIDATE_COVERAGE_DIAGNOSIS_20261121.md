# G11 候选覆盖只读调查合同

## 目标、身份和边界

Parent `PACKING-SEARCH-20261119`，subtask `G11-COVERAGE-DIAG`，generation1，owner `test/claude/glm-5.3`，depends_on none。代码基线 `e038ab546a0b876fc855a5bcb1172b61dadc67ce`；受测产品仍为 `2ec2adb9dec8e15d441216e1e5ae19ef4bcd3822`，原G11冻结合同绑定其实际构建和dirty字节。派发线程的完整plan_revision绑定本合同和调查输入索引。

目标：以G11同一快照和真实抓取绑定包络，区分“已枚举位置全拒”与“限定域内还有未提供的准入合法中心”，并定位生产候选链的第一个遗漏边界。这是离线准入调查；合法仅指原SelectedPoseAdmission通过，不代表IK、连接、撤离或完整执行可行。

允许在本任务evidence目录编写、修正和测试诊断脚本，保留每版脚本及失败日志；写本任务role note、线程Reply/Result和生命周期队列。禁止修改src、scripts、配置、测试、install、依赖、任何受测实现或既有证据/判定/哈希；禁止build、Gazebo、ROS服务/动作、物理运动、评分案例、外部数据替换。现有安全余量、支撑、释放高度、unknown语义、包络生成参数一律原样。无回波、第二视角、结构先验、连接回放均不在本任务范围。

## 原始输入和调用入口

输入根A：`docs/status/evidence/g11_connection_repair/20261121/`。
输入根B：`docs/status/evidence/g11_observation_review/20261121/`。
输出根D：`docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/`。

必须读取：

- A的freeze/identity.json、protected.sha256、build01/manifest.json、freeze/source_archive.json。
- A/claude_eval/coverage1/runtime/prepare/boundaries.jsonl及其原始gzip CDR：Prepare请求/响应、GetSnapshot、ReadSurface、9页ReadCells、scene_request/response、quality请求/响应及可用候选诊断。
- A/claude_eval/coverage1/runtime/map_owner/ 中实际几何/config；定位只按消息身份/索引，不从当前默认配置猜测。归档body/场景只用作输入身份，不以仿真网格替代部署几何。
- B/REPORT.md、audit.py、audit.json、inputs.json：352唯一分支，320 outside_hull+32 volume_unknown；22姿态/11中心；9页地图；其中free百分比不作为容量判据。
- A/claude_eval/DISCUSSION_SUMMARY.md仅为讨论背景，原始CDR优先。近似包络图片不是几何输入。

实际消费者：`luggage_planning.joint_operation.placement_admission.BoundPlacementAdmission` → `luggage_packing.selected_pose_admission.SelectedPoseAdmission` + `KnownFreeVolume`。归档辅助：`joint_operation/admission_replay.py`、`scripts/production/replay_placement_admission.py`、`test/test_admission_replay.py`。生产枚举入口：`placement_prior/requests.py:enumerate_placements`、`joint_operation/placement_frontier.py:eroded_xy_bounds/FrontierCursor`以及实际prepare选择/续搜调用方。已有包络内缩边界算法必须调查，不能预设项目缺少这项能力或另造一套规则。

## 执行步骤与验收阈值

### D0：身份、输入和环境资格

先按线程claim。运行原A/protected.sha256逐项校验（预期7525/7525）；校验新调查input_manifest.sha256。以原build receipt/import路径证明使用安装后的同一产品，记录HEAD、dirty内容摘要、Python/Numpy版本、CPU/可用内存、完整argv与UTC/monotonic时间。只读脚本通过scripts/production/run.sh进入安装环境，不将src包目录加入PYTHONPATH来覆盖产品；允许将测试fixture目录用于独立方法控制并明确标记。

解码CDR前验证stored/raw哈希；352分支以完整branch ID唯一计数，输出原始重复事件数与原因数。读取9页检查顺序、cursor、done、身份一致、states长度和x-fastest布局；与B中审计结果逐位一致。必须绑定surface和volume相同epoch/revision/config/geometry身份、container绝对Z、world_from_container、实际源与清晰的高度语义。

归档admission目录可能为空，不能因为文件夹存在宣称有可用ReplayStore。优先读取真实内容寻址对象；缺失时仅从原始CDR、admission_inputs和归档scene/config恢复同一快照。恢复过程逐字段记录来源与规范化规则；不得把新生成摘要冒充原snapshot_sha256。若不能证明原surface/volume/transform/参数内容等价，则该项not_evaluated并列缺件；不得混用今天地图。可继续不依赖缺件的调查。

### D1：复放方法资格与352分支一致性

先使用现有生产谓词/重建辅助，建立独立控制：合法内部小箱pass、墙外fail、unknown交叠fail、occupied交叠fail；以及错误地图身份、缺变换、包络重复旋转、释放/落稳混淆必须被识别并拒绝或not_evaluated。控制数据是fixture，绝不能填充现场缺件。每类至少1例，通过同一诊断CLI运行并记录具体原因与退出码；合法case不得被全拒实现蒙混通过。可复用test_admission_replay中的现成控制，记录实际数量，不硬抄测试总数。

然后每个唯一归档分支执行一次原SelectedPoseAdmission，使用该分支原attachment、settled pose、release gap、margin、solver_params和快照；禁止按箱型平均包络。验收要求352/352 accepted与reason逐条精确相同（320/32）；分支数、唯一身份数和预期集合独立从CDR确定。几何重水化核对名义/保守尺寸、R_bc、释放旋转/中心、抓取digest；按原辅助的精确规范比较，若仅有浮点转换差异必须报告最大残差和发生环节，不自加物理容差。

发现首个判定不一致先定位重建/方法错误；保留全部失败中间输入。方法尚未资格化时不运行大域搜索、不发布覆盖结论。恢复后只重跑受影响阶段，版本和调用总量入账；不能把失败尝试删掉。原生产replay辅助如自身失败，报告其缺陷，不修改产品；证据目录适配器须说明绕过范围并用独立变换/原调用方对照，不能假称官方CLI通过。

### D2：预先冻结离线搜索域

D1通过后、看到新中心结果之前写domain.json并哈希归档。固定floor层；z=原hull.floor_z+该分支实测箱高/2（container绝对）。只保留现场已有两种放置朝向及原352分支中出现的实际绑定几何。按完整attachment digest、目标quaternion、solver_params、release_gap、margin、snapshot identity分组；不以箱型、位置或近似尺寸合并。每组保留其原分支映射；报告独立组数G。

定义D-grid：以原grid origin和resolution为相位，XY=origin+(index+0.5)*resolution，索引覆盖归档nx×ny全部格中心。先检查真实hull的中心域；域外点仍记为hull外，不静默漏掉。此阶段不按free比例、Atlas或原生成器筛选，避免把同一个遗漏复制进诊断。所有G组×全部XY都由原谓词判定；允许复用相同不可变volume前缀和每组gate实例，不得改变其语义。

D-offset：相对于D-grid加(resolution/2,resolution/2)的第二相位，仍限定原grid XY外包范围，并明确边界包含规则；D-local：原11中心分别沿±X/±Y和四个对角方向偏移{resolution/2,resolution,2*resolution}，仅保留原hull中心域内；保留原点作正交对照。所有位置按整数格/半格键去重，不能用粗糙浮点round隐藏窄通道。先原点与D-local，再完整D-grid，最后D-offset；每层按XY索引轮转所有组，避免前一组耗尽全部预算。domain.json记录各集合理论总数、交集/去重规则、顺序、程序版本和预计调用数。

“原池之外”严格指与原11中心不同、但仍处于预声明域内；匹配原中心只用1e-9m数值容差，此容差不传给几何判定。报告已评估/未评估精确键集合和每组/相位覆盖率。有限网格及半格没有连续空间完备性；即使全扫完也不得宣布所有连续位置均不可行。总预算耗尽时标coverage_incomplete并保存游标，不启动另一场实验偷偷补齐。

### D3：见证复核与生产遗漏归因

每个被接受点记录完整位置/朝向、绑定组、原快照身份、原谓词全部诊断和与原池最近距离。若有新合法点，选择至多12个确定性见证（各深度区/绑定组首个，再按稳定ID补足），经原BoundPlacementAdmission复核。若无法重建其完整上游对象则该复核not_evaluated，不能声称完整调用链通过。全部已接受点仍保存在压缩表中，不只报告见证样本。

每个见证绘制真实包络8角/落稳与释放姿态、原hull含斜面、相交unknown/occupied格；绝不二次旋转容器轴AABB，逐角核对Z与包含关系。图与机器数据使用同一数值对象；无法重建的对象不填近似形状冒充实证。

追踪同一生产输入的 nominal pool→retention→区域/朝向→抓取绑定→bound_frontier→continuation/cap→admission。利用归档placement_frontier_progress、placement_attempt、candidate_accounting、时间/预算事件以及有效profile值，说明只有region2/11中心的第一原因：未生成、被过滤、截断、未续搜、预算未尝试，或其他有证据原因。禁止把EXHAUSTED日志本身当全域完备证明。

对已有eroded_xy_bounds和FrontierCursor，检查见证是否在其几何域、采样相位和实际启动集合内；用同一输入纯离线重放最小生成器/续搜边界（最多1次每独立组；不调ROS/native）。若缺历史调度/抓取输入无法复现，明确source-established机制与hypothesis区别，不编造历史轨迹。至少为每个结论给原事件ID、调用点和一个可运行反例或直接原始记录。发现准入合法中心只支持几何候选覆盖缺口，不支持路径/装箱能力。

### D4：判读、性能和建议

必须分开输出：

- task_execution（complete/incomplete）、replay_method（qualified/not_evaluated/fail）、original_parity（matched/mismatch/not_evaluated）、domain_coverage（complete/partial/not_evaluated）、unoffered_admissible_witness（found/not_found/not_evaluated）、whole_motion_and_product（not_evaluated）。
- 352分支原判与复放逐条比对；搜索域和采样完整性；原池之外准入合法中心及逐组/深度/朝向/相位拒绝原因分布。这是必交三件套。
- 有新合法见证且复核通过：证明限定域内原候选池覆盖有缺口；再按生产入口确定最小修改点。无见证：仅限定已测试域/绑定/相位内未发现；不能推出观测不足、物理不可放或ULD已满。不得把unknown改free做“修复实证”。
- 时间分开记解码、恢复、volume索引一次性构造、每组gate构造、原分支判定、域扫描和生产生成器；报告调用数、总时长、p50/p95/max、peakRSS、未归属时间。并发区间按union，不把诊断扫描时间当生产准备时间。
- 建议最多3项，每项写证据等级、现有代码接入点、性能上限、二阶风险（例如生成量/抓取组合爆炸、深区饿死、占用缓存寿命、跨快照复用）、必要行为控制。先查已有内缩/续搜机制，避免重复实现。安全阈值和生产策略修改留给工程下一代。

## 资源、次数和终止

整个调查从claim起<=4h墙钟；方法资格/身份恢复<=60min，域扫描<=120min，其余用于归因与报告。<=2,000,000次准入调用（含控制/失败重跑/见证复核，逐类计数）、最多2 CPU worker、总RSS<=8GiB、新证据<=4GiB、磁盘保留>=20GiB。域过大则按冻结顺序有界执行并报告partial。禁止以更粗网格偷偷替代原域或更换geometry减少总数；可申请下一代但本代必须如实收口。

现场每唯一分支/每域键只计一次正式结果；诊断脚本修复允许在该总预算内重跑受影响数据并完整保留attempt记录。无评分样本；重复执行不估计可靠性。不存在“连续N通过”概率验收。通过任务要求D0/D1全部满足、D2声明域100%完成、D3对已发现见证有合格复核、D4三件套完整；否则任务blocked/incomplete，完成的测量仍有效。域全拒可作为完成调查，不能变成产品pass。

身份漂移、内存/磁盘/时间/调用上限、关键输入缺失、方法对照失败均停止依赖阶段并保存证据，不触碰其他代理进程。

## 精确启动程序与诊断CLI要求

执行前后：

```sh
sha256sum --check --quiet docs/status/evidence/g11_connection_repair/20261121/protected.sha256
sha256sum --check --quiet docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/input_manifest.sha256
```

Claude在D目录实现一个薄诊断CLI `investigate.py`；它只解码/调用现有安装产品并写证据，不复制/替换准入谓词。必须提供以下固定接口，每一步成功后才能执行依赖步骤，所有stdout/stderr/exit/wall时间保存到commands.jsonl：

```sh
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage inputs
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage controls
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage original
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage domain
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage sweep
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage attribution
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/investigate.py --stage report
```

退出0=该阶段规定工作完整，2=输入/身份/方法失败，3=预算或缺件导致incomplete。缺件不得吞异常变成0。报告阶段始终允许执行，但自身退出0只表示报告写完，不覆盖前序结果。在首次批量复放前冻结诊断脚本版本；后续修复保存旧版并标新attempt，切勿宣称它从开始就是当前版本。消费者复杂度超出薄适配器时停止并记录所缺工程能力。

## Dump matrix与交付

| 边界 | 必留数据 | 触发/窗口 | 格式、上限、复核 |
|---|---|---|---|
| 原输入→恢复快照 |CDR索引/raw哈希、页cursor/identity、surface/volume/hull/frame来源 |本次静态输入，无传感器时间窗 |inputs.json、snapshot.json.gz，<=256MiB；inputs阶段逐页验证 |
| 绑定→准入 |全部352唯一原输入/预期/actual/reason/diff |全部案例；首个差异保留完整输入 |original.jsonl.gz、parity.json，<=256MiB；original阶段 |
| 控制→判定 |每类fixture、明确预期、实际exit/verdict、故障版本 |所有正负控制含失败 |controls/，<=128MiB；controls阶段 |
| 搜索域→扫描 |domain.json+hash、完整键空间定义、每组/相位covered/unattempted、调用耗时 |每10,000键或30s落检查点，先到者触发 |sweep.jsonl.gz、coverage.json、checkpoint.json，<=2GiB；sweep阶段 |
| 见证→原生产链 |最多12个精确几何图、原gate复核、生成器输入输出/事件去向 |每个选定见证及首个归因分歧 |witnesses/、attribution.json，<=512MiB；attribution阶段 |
| 全局 |代码/输入/输出SHA、命令日志、资源、所有失败与not_evaluated |启动/阶段终态/收口 |REPORT.md、summary.json、timing.json、manifest.sha256；report阶段 |

追加机器输出最多4GiB总限额优先；达到限额保留checkpoint与失败摘要停止，不删除已保存案例换取继续跑。所有历史FAIL/not_evaluated原判不动。交付一份中文REPORT、机器三件套、精确见证图（无见证则拒绝案例图）、最小复现argv和缺件清单；role note按FORMAT验证。提交仅本任务新增诊断/证据/协调文件，禁止夹带他人dirty更改，Result列实际commit/tests/预算/范围。无新的live验收派发权限。
