# OCC 结构优化：冻结验收口径

- date: 2026-11-02
- author: reviews / codex / gpt-6
- status: approved
- parent: OCC-QUERY-INDEX-20261025
- applies_to: docs/plans/OCC_STRUCTURE_OPTIMIZE_R2_20261102.md
- baseline: a34472d0682f35172d1fc80a0cfb654a0b8ddc16

本文件直接确定验收，不再把指标、阈值或场景交回实现者选择。范围限结构整理，不是双后端完整验收、实机性能认证或合入master授权。实现工具及测试可以新增；产品修改从独立工作树进行。

最新验收结果（2026-11-02 20:01）：**G1–G6 PASS，已收口**。产品`a4ac889e`，工具`18fa18ce`，证据`perf_lock_affinity`；见 `docs/agents/reviews/2026-11-02_2001_occ-structure-final-acceptance.md`。以下§0中的“当前未评/尚未开始”描述保留19:43冻结时的历史状态，不代表最新结果；验收规则不变。

## 0. 最终收口规则（2026-11-02 19:43，优先于历史评审措辞）

用户要求一次性给全标准并停止逐轮追加。本节将必需门、已通过项的复用、剩余工作和结论边界合并固定；§1–5保留具体fixture及命令。本节与历史线程/评审中的建议冲突时，以本节为准。结构/行为/ROS2/证据要求不再扩展，性能的场景、3次预热、30对、P95、1.10及原始证据要求不变。

### 0.1 本轮对象与现有结果

- 产品A=a34472d0；产品B=a4ac889e；已交付工具T=6669a1c9。后续工具修复另记SHA，产品文件仍按B校验。
- 现有M1–M8/S1–S9的30组回放、180个顶层测试（含subtest的JUnit为267条）、ROS2候选安装导入、ROS1删除和store锁/投影边界，保留其已有通过结果。仅工具或性能环境变化不要求重跑这些门；只有具体证据证明相关产品/输入改变或原判官遗漏了本文件已有断言时，才重跑受影响项。
- archive_manifest_supplement的1326文件、yaw及工具哈希校验、篡改拒绝、失败候选独立输出作为当前归档验证接受。它不证明最初冻结时就不可变；这个历史局限必须披露，但**不再作为额外阻断项，也不要求重建历史证据**。
- resident_perf和resident_perf_run2保留为A/A未取得资格的诊断结果；没有候选A/B性能结论。现阶段唯一未通过的必需门是§4局部性能门。最终报告需如实合并已有证据，不为填写报告重跑产品。

### 0.2 全部门清单（不再追加）

| 门 | 唯一通过条件 | 当前处理 |
|---|---|---|
| G1 版本/证据 | 产品、工具、输入可识别；期望只读，哈希与组/步骤齐全，失败保存到独立输出 | 复用6669a1c9补证；事后归档局限按0.1接受 |
| G2 行为 | §2既定30组逐步字段相等；yaw已知具体差异不改；不删独立参考 | 复用replay_r2 |
| G3 回归 | 原14文件及既定新增测试全通过，failure/error/skip/xfail均0，测试集合不减少 | 复用已有报告；不新增测试矩阵 |
| G4 结构/ROS2 | 指定ROS1链删除；ROS2安装导入；整次事务锁、公开调用和输出隔离保持 | 复用现有证据；1406/1074行不阻断 |
| G5 性能资格 | 0.3环境/协议齐全；四组A/A时间及内存max/min≤1.10、样本齐全、捕获探针通过 | 当前NOT_EVALUATED，允许修环境/工具后新run |
| G6 性能比较 | G5全部通过后，同协议四组A/B；时间P95与分配峰max的B/A分别≤1.10，8项AND | 尚未开始；通过才能闭合完整验收 |

### 0.3 性能执行条件一次列全

1. **资源互斥**：父进程从资格检查开始到A/B结束始终持有`/tmp/elfin-occ-backend-perf.lock`排他锁；拿不到锁则等待，不产生计分样本。记录锁获取/释放。不得关闭其他人的进程。
2. **环境一致**：同主机/解释器/NumPy/输入/配置；A、B及两侧A/A worker设置同一非空CPU affinity集合，并从每个worker读回记录。集合在计分前冻结、全run不变；可选一个逻辑CPU或固定多个，不要求必须单核/隔离核，也不要求改BIOS、关睿频或取得root。
3. **环境记录**：记录CPU型号、affinity、线程环境变量；run开始/结束读取负载和所选CPU的scaling_governor。负载没有新增的数值通过阈值；governor不可读取时明确记unavailable及原因，不因此自动失败。原标准并未要求某个governor值，不能事后把performance governor或“完全空闲”追加成硬门。最终可测性由既定A/A判定。
4. **进程与计时**：每组/指标A、B各自常驻worker，先导入、建图，再同PID预热3次和计分30次。预热和计分PID必须一致、序号递增。计时只包围完整surface_columns调用及输出构造；不含IPC/导入/建图/gc.collect。GC控制和结果释放按§4执行。
5. **交替与采集**：A/A和A/B都为15AB+15BA；时间关闭tracemalloc，内存另测。每个内存worker执行8MiB NumPy探针，捕获至少90%。每对保留PID、版本、组、指标、先后次序、序号及原始读数；A/A数据也必须落盘。
6. **统计**：每侧每组3次预热不入统计，30个计分全部入分母；时间P95=排序第29个；内存=max(peak-current0)。不得删除慢样本、用中位数替代P95、跨组平均、改成批处理均摊延迟或事后改变样本量。中位数、极值、先后次序差异可作诊断报告，但没有新增判门。
7. **执行顺序**：先四组完整A/A；任一资格不通过或缺样，保存并结束本次，性能NOT_EVALUATED，**不启动A/B**。资格全部通过才进入同run的A/B。1.10不放宽；不要求多轮连续通过。一轮合格A/A加一轮同run全通过A/B就足够。
8. **重跑纪律**：不得自动循环直到PASS。同配置失败后可停止并交付NOT_EVALUATED；若重跑，必须先记录具体环境/工具修正或可观察的环境恢复，使用新目录，保留旧run。无需先证明所有波动的因果机理，也不要求消除先后次序效应后才能测量；不存在“分析报告必须通过”的附加门。

### 0.4 最终三态

- **PASS**：G1–G4既有结果有效，G5资格通过且G6八项全部≤1.10。只认证本轮结构整理和有限输入回归。
- **FAIL**：有效证据显示G2–G4已有合同被破坏，或G5合格后G6任一超门。工具/证据错误先定位到对应门，不冒称产品性能退化。
- **NOT_EVALUATED**：G5未过、环境/证据缺失、计分未完成；不是产品PASS，也不是产品退化。当前总状态即此。NOT_EVALUATED可以作为本次工作的最终交付状态，不要求无限追跑到PASS；但不能称“冻结验收全部通过”。

### 0.5 保留边界：只限制结论，不产生新验收任务

- 分配量稳定只证明被追踪的分配稳定，不证明计算耗时稳定。
- 同为基线的A/A波动不能归因于候选；调用先后与延迟相关不等于已识别父进程、调频或调度的因果贡献。可以保留原因未知，不要求逐个证明。
- 中位数稳定不能代替P95；tracemalloc不代表RSS或全部原生内存。
- 四组有限样本不是实机时延/吞吐/稳定性保证；没有单次调用成功概率或长期可靠性主张，故不新增可靠性campaign。
- 不要求Gazebo、O5–O9、运动、实机、双后端功能适配、master合入或更多文件拆分。这些是后续独立任务，不得用来阻断本轮。

### 0.6 禁止逐轮增项

后续review只能逐项引用G1–G6及§1–5已经写明的断言，指出具体证据与可复现违例，并限定受影响的修复/重测。没有对应条款的改进意见列为可选，不阻断、不改写PASS。

任何新增场景、指标、阈值、重复次数、归因证明或部署要求，必须另立后续任务或明确修订合同，不得回溯应用到已执行run。仅发现具体产品/判官缺陷时可按已有条款返修；不能以“还可以更严谨”为由重新打开已收口事项。

## 1. 版本、环境与执行顺序

固定源基线A为上述SHA；B为每阶段提交后的干净产品树。比较时使用同一主机、Python、NumPy、CPU亲和范围和配置；普通行为门不需性能锁，性能门持有`/tmp/elfin-occ-backend-perf.lock`，占用则排队。记录版本、依赖、CPU、工作树状态、实际导入路径。禁止误加载主工作区或其他install的产品模块。

先作准备提交T：仅增加测试参考、输入生成/回放/比较工具和命令说明，不改产品。以A运行T生成冻结输入和逐步输出；保存产品SHA与工具SHA，基线产品文件hash必须等于A。准备成功后才做阶段1–4产品提交。证据存`docs/status/evidence/occ_structure_optimize_20261102/<run_id>/`，每次新目录，不覆盖。

输入、期望、工具及配置全部SHA256入manifest；基线输出生成后只读。B不得重写期望。非有限输入用显式类型标记或NPZ保存，不能写非法JSON NaN；数值状态用little-endian数组/float.hex，JSON用排序key、无NaN的规范格式。保存索引、shape和dtype，不只保存摘要。

执行顺序：准备T → 阶段1删除 → 阶段2a移测试参考/删标量 → 阶段2b统一depth miss → 阶段3表面算术 → 阶段4store抽取 → 最终组合验证。每阶段独立提交，失败不得进入下一阶段；修复后重跑受影响门，保留失败工件。

## 2. 行为保持：A的生产路径是主判官

每个固定序列在A和B各执行一次并逐步比对；输入由A侧冻结，双方进程隔离。所有步骤必须零差异：体素、active mask、log-odds、geometry lock、sensor shadow全字段、source/label/instance、revision、depth采样相位、delta索引及其before/after载荷、表面v1/v2、操作返回状态/诊断和异常类型。执行耗时、对象地址和测试环境路径不属于行为字段，其他排除项必须在T的manifest明确列出，不能评分后添加排除字段。

store同时比较epoch/revision/digest、pending/confirmation、查询可用性、旧快照内容、三种输出投影。测试时钟固定为可推进的假时钟；不同进程产生的句柄token可按各自首次出现顺序建立双射，验证身份关系与生命周期，不要求随机token文本相等，不得归一化map revision/digest或错误状态。

### 固定输入矩阵

以下每行是必需组，组内步骤全部AND。已有测试可复用，但必须保留输入与逐步状态；不是只打印pytest通过。

| 组 | 固定程序 |
|---|---|
| M1 阈值/饱和 | mapper尺寸(.12,.12,.12)、center(0,0,.06)、yaw0、resolution.02、默认概率参数；点(.01,.01,.05)无原点hit 100次，再以origin(-.2,.01,.05)到(.2,.01,.05)的射线积分100次；每步记录，必须实际覆盖occupied/free阈值两侧及上下饱和，否则工具准备失败 |
| M2 几何锁撤箱 | 同M1新地图；center(.01,.01,.05)、size(.04,.04,.04)、yaw0放箱；执行M1的miss射线100次，然后撤同一箱；几何锁期间主占用受保护、shadow记录miss，撤箱后逐字段等于A |
| M3 重复/平票 | 同M1；同一调用含重复点(.01,.01,.03)两次，标签1/2、实例11/22，再分别命中(.01,.01,.03)标签1与(.01,.01,.07)标签2；记录顺序与标签决胜，不用排序改变输入 |
| M4 非方形/旋转/边界 | 复用A中test_cargo_grid_projection的seed193混合网格（.01/.02/.05分辨率）及test_depth_view_rays的全部参数化裁剪/旋转用例；生成器冻结实际参数、随机数组、每一步状态；至少包含active外、门边缘、终止带和被拒绝射线 |
| M5 无效/空 | 同M1新图；空输入，然后分别输入x=NaN、+Inf、-Inf的点，再输入有效点；有/无origin各一条独立序列；返回或异常及状态均保持A，不把现有拒绝语义改成吞错 |
| M6 reset | M2撤箱前状态分别复制为两条序列，执行preserve_placed=True/False，各自继续一次有效hit和一次miss；比较所有状态及revision |
| M7 depth专用 | A的test_depth_view_rays全部用例（包括有界采样轮换）逐步捕获；参考运行A的integrate_depth_view，不调用B的miss helper |
| M8 yaw既有差异 | 固定使用docs/status/evidence/occ_structure_review_20261102/yaw_scalar_vectorized.json内原始cloud/rays/config。B必须完全等于A向量化结果；测试侧标量必须重现已保存标量结果及具体差异位置和值，不能只检查差异数量≤3或≤10 |
| S1–S9 store | 固定A现有store/anchor/confirmation/projection测试的所有输入及假时钟，另为缺项补序列：同ID同payload、同ID异payload、前提拒绝、迟到确认、仅metadata更新保留旧快照、修改三种投影的嵌套输出不污染快照、注入索引发布失败、失败后旧句柄继续读取、显式reset恢复新查询。每类至少1条；每条至少有初态/触发/后续读三次状态记录；具体构造复用A测试fixture，缺项由T以该fixture及公开操作确定性生成并冻结 |

M1/M2的阈值覆盖依据实际log-odds轨迹判定，不能用“执行100次”代替覆盖证明。M4/M7/store若A某个现有断言失败，保留证据、该门FAIL，不能修改A或删测试使基线看起来通过。结构重构不顺手修复已有行为缺陷。

标量参考只在M1–M3已验证等价的部分承担独立oracle；全量行为保持仍以A生产路径为准。若准备时发现其他既有差异，记录具体输入/字段并阻断受影响的标量等价断言，不放宽A/B主门。表面公式的独立oracle保留A测试里的逐列标量期望，不允许改成调用新共享公式。

## 3. 回归、ROS2与结构门

R2第4节列出的14个pytest文件每阶段各跑一次，最终组合再跑一次；新增参考/回放/生命周期测试加入同一命令。预期测试节点列表由T收集冻结；不得减少、删断言或新增skip/xfail。全部通过且skip=0、xfail=0、error=0；缺部署夹具或依赖记NOT_EVALUATED，不算通过。非预期删除测试节点为FAIL。

阶段1额外：生成全仓源码/launch/CMake调用清单，确认指定ROS1节点及专用符号删除后无活跃引用；历史文档不算运行引用。ROS2节点、可执行安装项保持存在。对`cargo_volume_mapper.py`执行实际ROS-free导入；ROS1/ROS消息依赖不得残留于该算法模块（含延迟导入），这是架构门而非行为替代。

最终ROS2安装/导入门在独立候选workspace、Humble环境执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to luggage_perception --build-base build/occ_structure --install-base install/occ_structure
source install/occ_structure/setup.bash
python3 -c 'import importlib.util; from ament_index_python.packages import get_package_prefix; from pathlib import Path; p=Path(get_package_prefix("luggage_perception"))/"lib/luggage_perception/cargo_volume_mapper_node.py"; assert p.is_file(); s=importlib.util.spec_from_file_location("occ_structure_node_smoke",p); m=importlib.util.module_from_spec(s); s.loader.exec_module(m); print(p)'
```

固定绝对输出路径并存日志，确认安装包prefix来自候选。只加载模块，不调用main、不初始化运动或Gazebo。缺ROS环境为NOT_EVALUATED；这是安装/导入门，不宣称服务在线运行通过。

阶段4额外：R2列举的公开方法/属性及原模块import路径仍可用；值类型移出后原路径可显式重导出，不引入动态转发。store保留整次apply_update锁和状态所有权；投影函数只接收snapshot及显式geometry/request/frame参数，返回独立容器。故障注入必须证明事实已提交、查询关闭、旧句柄存续与reset恢复，不仅检查代码中有try/except。

## 4. 表面投影局部性能门

只在阶段3及最终组合版本执行，四组固定为32×32×32和90×75×40，各空图/放置箱。resolution=.02，inner_size=(nx*.02,ny*.02,nz*.02)，center=(0,0,nz*.01)，yaw0，默认cuboid/概率参数，max_raycast_points=None。实际shape必须等于指定值。箱center=(0,0,.2)、size=(.2,.2,.2)、yaw0、默认标签；各组构造一次地图，在计时外完成。无随机输入；本门seed固定0仅供工具需要，不额外生成场景。

测同一公共全图surface_columns完整调用，包括返回列表构造，输入状态相同；A/B分别在各自干净进程运行常驻worker，计时在worker内，不含IPC、导入、地图构造。每侧3次预热；30对评分，奇数对AB、偶数对BA（15AB/15BA）。调用前gc.collect且计时内暂禁自动GC，调用后恢复；旧结果先释放，当前结果保留到测量结束。

- **时间**：tracemalloc关闭，perf_counter_ns测每次完整调用。P95取30样本排序第29个。四组各要求P95(B)/P95(A)≤1.10。
- **内存**：另跑同样3+30次，tracemalloc启用；地图构造、gc.collect和前次结果释放后取current0、reset_peak；调用完成且结果仍存活时取peak-current0。每侧取30次的max；四组各要求max(B)/max(A)≤1.10。记录每次current0/current_after/peak。只称“被tracemalloc捕获的分配峰”，不称RSS或全部原生内存峰。
- **可测资格**：每个worker先探测np.empty(1048576,dtype=float64)的新增峰至少8MiB的90%，否则内存项NOT_EVALUATED。正式比较前按相同协议跑A/A；每组时间P95和内存max的两侧max/min均≤1.10，且基线分母>0，否则该组测量不合格，NOT_EVALUATED。不择优挑轮；可修环境后另开run，旧run保留。
- **判定**：四组×两指标全部AND，任一有资格组超1.10即FAIL；缺样、NaN/Inf、错版本/输入为无效证据，NOT_EVALUATED。不得跨组平均。报告每组原值和比值，不能只写PASS。

该AND门只表示四个固定fixture在这次受控测量中的回归不超过10%，不宣称每次调用成功率或实机可靠性。后续真实点云/双后端性能比较另行执行。

## 5. 证据与最终判定

每个run保存MANIFEST.json（A/B/T、环境、输入及工具hash、dirty状态）、COMMANDS.sh、baseline/与candidate/逐步状态、pytest JUnit、差异报告、性能逐样本JSONL与summary、结构调用清单及STATE_OWNERSHIP.md、FINAL_REPORT.md。失败先保存输入前缀、首个差异前后状态、操作/查询结果、stdout/stderr、退出码，才能修复或重跑。冻结数据有hash但没有可读取载荷，不算完整证据。

PASS：全部必需行为/回归/结构/ROS2门通过，性能四组有资格且全部达标。FAIL：有可复现行为差异、测试失败、结构违约或有资格性能超门。NOT_EVALUATED：缺依赖、缺样、采集不可见或环境资格不足；不得写“完成验收”。同时存在FAIL与缺项，总结为FAIL并列缺项。

行数分别报告产品/测试/退役代码及移动量，不设最低减量和单文件硬性上限；超过约800行解释职责。测试独立性与状态边界优先于少几行代码。本计划不要求Gazebo、O5–O9或实机，不因此外推这些未测能力。验收工具与输入冻结前允许非计分调试，正式对照不能混用产品版本。
