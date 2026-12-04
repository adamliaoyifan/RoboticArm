# 现有 Surface 版本原地收尾计划

- status: proposed
- workspace: /tmp/elfin-occ-octomap-perf-cursor-g1
- base_revision: 927d64a9768c716c3dfff24783111bfcf5dadffa
- comparison_revision: f6fca3e5bccf4abf8678dc1fc605cbfa2480b8ae
- supersedes: 评审记录中从 f6fca3e5 新建独立候选的建议；用户明确要求沿用现有 worktree

## 目标与边界

直接在当前 Surface 版本增量修改并创建新提交；不创建新 worktree、不重写历史、不整体 revert 2c7def99。保留 Surface 按块重建、不可变域的 active_count 缓存、调用方持有 OccupancyScan、每帧复用 KeyRay，以及统一诊断接口。移除已证明会拖慢 Off 的逐格诊断对象，补齐新 domain 首查证据，再冻结同一候选进行有限矩阵回归。

只改该 worktree 的 src/uld_occ_observer。主仓库协调文档和证据仍使用现有 docs/agents 与 docs/status/evidence。discretize 默认关闭，默认 YAML 字节不变；不改概率、域边界、射线、maxrange或正式门限，不启动 Gazebo，不启动正式O5/O6/O7或生产迁移。

## S0：保存版本和运行身份

开工前确认 HEAD=927d64a9 和包内状态；出现其他代理新改动先记录，不覆盖。证据新建 `docs/status/evidence/occ_owner_b1/occ_surface_inplace_closeout_20261028/run01/`，保留初始状态、后续diff、构建记录、完整identity。旧AB、split、Surface目录只读。

对照使用已有经过SHA校验的 f6fca3e5 二进制；若需重建，使用归档源码解压到独立build输入目录，不注册新git worktree。记录归档SHA、编译选项和实际加载库。不得静默用927或2c7替代基准。

## S1：代码收尾

| 位置 | 修改内容与所有权 |
|---|---|
| include/uld_occ_observer/profiling.hpp | 保留OccupancyDiagnostic统一收集/导出；删除域判定、free/occupied插入、hit删除的逐key Timer接口及Cost字段，或将其明确移出产品构建。本轮优先删除已失去定量价值的细拆项；保留原九个顶层span和既有Detailed嵌套span。不得将计数写回分散到多个类。 |
| src/occupancy_grid.cpp | 移除上述逐key timer调用；Off循环不构造细拆计时对象、不读拆分时钟、不更新可选计数。原始域判定/插入/删除和命中优先规则保持。OccupancyScan输出约定及每帧KeyRay复用保持。 |
| src/observer.cpp | 保持Fusion覆盖apply、mutation及block写回；清理时间可保留每帧至多两个粗span，但不得移动到total计时之外制造收益。receipt仍由统一诊断接口导出。 |
| src/serialization.cpp、相关测试/README | 对删掉的细拆字段明确“不再提供”，不可用零伪装已测量；保持既有阶段字段，更新消费者兼容测试和最近文档。历史报告仍按旧schema解释。 |
| geometry.hpp/.cpp | 保留call_once域缓存。新增受控的首次初始化观测接口，区分本次是否实际执行初始化、几何格访问数和初始化时间。写权限留在UldDomain，缓存发布后只读，失败允许call_once重试。 |
| snapshot.cpp、SurfaceProfile与序列化 | scanned_cells继续表示本次块条目访问数；新增domain_init_performed/domain_init_scanned_cells/domain_init_ms（仅profiling启用时提供，Off标未采集）。首次调用总时间仍包含域初始化；缓存命中两类扫描都为0。Surface仍由当前块重新汇总known/occupied/top，不修改旧快照。 |

新增域初始化观测由真实执行call_once初始化的调用记录；并发等待者不能都报告全图扫描。Off无时钟路径与带profile路径共享同一计算实现，不复制几何规则。

## S2：冻结前行为测试

Release、OctoMap1.9.8。运行全部包内CTest、既有CLI测试与受接口影响的序列化测试；ROS构建确认接口链路，无需Gazebo。所有必需检查零mismatch。

1. collect已有输出复用、Detailed到Off、有效前缀后非法端点、失败不apply、随后复用；完整free/hit及多帧概率保持。
2. Off/Stages/Detailed概率、关键receipt、列摘要一致；Off不报告采集到的诊断值。结合编译产物检查与实际开销对照确认热路径，而非只用源码字符串测试。
3. Surface与旧逐格oracle逐列比较x/y、active_count、known_count、has_occupied、top_z，覆盖普通域/倒角、空图、已知free、最高occupied变free、整列无occupied、顶板截断。构造快照删除格测试不宣称新remove接口。
4. 保留旧快照并更新新图，旧列内容不变，新列正确；正常restore及后续写入一致，失败restore不改变身份/图。
5. 同一domain不同snapshot的active_count初始化仅一次；新domain重新初始化；两个线程并发首查结果一致且仅一个初始化事件。新domain首次Surface总时间包含初始化，后续重建init次数和访问数为0，同快照命中块扫描为0。

失败保留输入/输出；修复后只重跑受影响检查。通过后在同一worktree提交所有包内改动，冻结新SHA。从提交重新Release构建并跑CTest，记录默认YAML哈希、编译器/flags、OctoMap包版本/ldd、binary/hash和干净状态。此前试运行只能称开发验证。

## S3：同配置性能对照

冻结产品新SHA 对 f6fca3e5，Release、Off、discretize=false。沿用四组lossless输入：1cm、0/20箱×30k/100k、原seed/offset=.5/cross=0。两侧surface=true，完全相同的integrate→acquire/ROI→同快照两次Surface→计时外概率与列摘要。AB/BA逐帧交替、分别累计地图，每rep启动新worker。

每组3rep，每窗3预热+30计分，共12 paired windows。每帧比较输入SHA、概率树SHA、列内容摘要，共396对帧；缺摘要、状态非预期或mismatch保存首个失败输入与双方状态，不得给性能pass。报告逐帧差值的中位、各侧P50/P95/max；中位采用第15/16项平均，P95为升序第29项。

两套判断必须同时报告：

- 本次无明显integrate回退门：每窗候选/基准P95<=1.10、max<=1.20；阈值是本次预先定义的回退容限，不表示允许放宽产品门，也不证明开销严格为零。
- 原数字门：30k integrate P95<=500ms/max<=1000ms；100k<=2000/5000；acquire/ROI/Surface<=100/250。每窗分别判定。30k若仍失败如实保留，不反复跑到偶然通过。

只有新版本Surface/query结果与基准一致才评价速度。查询发生在帧间，integrate仍反映整个既定查询工作负载，不声称所有差值单独来自计时对象删除。

## S4：新domain首次Surface补测

四组各30个独立新worker/store/domain。每次只融入该组冻结manifest首个有效帧，然后第一次Surface，再立即第二次；首次的构造/融合时间另外记录，不并入Surface，也不能预先调用column_active_counts。基准与候选同输入，AB/BA交替，各120次首次观测，内容与概率摘要计时外比较。

Off记录首查及第二次延迟，每组n30；首查须P95<=100ms/max<=250ms才能称该场景过数字门。首次未过而预热重建已过，应明确区别，不能把初始化移出计时而不报告完整成本。

机制确认另用候选Stages，同四组各30个新domain，共120次，不将Stages耗时冒充Off。首查domain_init_performed=true、domain_init_scanned_cells=shape乘积；块扫描计数与实际块条目数一致。第二次cache_hit=true、两类扫描0。S3预热后新revision重建的域扫描应为0，这一点另用各组3帧小型profile回放确认，无需重新跑24窗Detailed战役。

## S5：运行纪律和判定

全部重负载互斥锁 `/tmp/elfin-occ-backend-perf.lock`；锁忙是未启动，不生成计分窗。预演最多30分钟，测试startup/目录保护/模式/两侧摘要；正式测量预算8小时不含等锁。启动60s、单帧180s、Surface60s、退出30s，之后terminate/5s后kill并wait。超时留完整错误和部分样本，不剔除慢样本。截止后未完覆盖not_evaluated，已观察失败仍fail。

harness identity必须包含两侧SHA、binary/harness/计划hash、配置几何/manifest全部帧hash、surface及profile模式、采样规则；拒绝覆盖旧数据，恢复仅允许身份完全一致。冻结最终命令写REPLAY.md后再派发Cursor，当前文档不等于任务已派发。

任何通过都仅是所列有限样本矩阵的AND回归判断，不是长期成功率保证。正确性零mismatch；诊断矩阵完整要求每必需窗口n>=30；产品数字失败不等于测量任务失败。

## 交付与后续

交付同worktree的新提交、TEST_REPORT、IDENTITY、REPLAY、逐帧原始数据、AB_REPORT、COLD_SURFACE_REPORT和FINAL_REPORT。最终分列：行为回归结果、诊断数字门结果、正式产品验收状态。正式O5/O6/O7未执行仍明确未完成；不解锁后端比较。

本轮不再做逐key时钟拆分，不优化域判定/哈希容器、不引入跨revision增量列维护。若30k依旧超标，再基于干净候选另立优化任务；避免在同一收尾中扩展算法范围。
