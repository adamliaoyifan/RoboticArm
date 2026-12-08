# ST-1A：规划离线诊断结果（2026-12-08）

- parent: PLANNING-STEP1-DIAG-20261208 / ST-1A / generation 1
- 冻结计划：`docs/plans/PLANNING_STEP1_OFFLINE_DIAGNOSTICS_20261208.md`
- plan_revision / tested HEAD：`4ce09a0134d0db257417a8b2546dfeec53b63cda`（master）
- 实际范围：5 份历史 prepare_trace、529 次原始连接、131 次 edge 1；没有修改产品、重建安装、调用 IK/规划器或启动仿真。
- 结论：离线账目与关联已完成；**不宣称八门全部通过**。时间闭合成立，但旧记录不足以证明路径级反向依赖和完整收益归因。ST-1A 按 blocked 交回 reviews；ST-1B 仍未派发，未执行。

## 1. 核心发现

| 案例 | whole_preparation s | 已计时独占 s | 无子阶段计时 s | 首证后 s |
|---|---:|---:|---:|---:|
| 03/1 | 272.947475 | 169.009247 | 103.938228 | 231.077900 |
| 03/2 | 86.278829 | 75.021271 | 11.257558 | 53.924271 |
| 03/3 | 638.724567 | 514.404666 | 124.319901 | 566.406651 |
| 04/1 | 203.690773 | 115.976008 | 87.714765 | 182.838527 |
| 04/2 | 244.984182 | 191.665467 | 53.318714 | 218.893721 |
| 合计 | **1446.625826** | **1066.076660** | **380.549166** | **1253.141069** |

逐案例、总体闭合误差均 ≤ 1e-6 s；半开区间扫描线只给最内层区间计费。相同界限没有可观察的栈深度时按 scope/stage/原事件索引确定次序。地图捕获、base/private scene、placement_candidates 等前置 root 区间及 plan_issuance 位于 whole_preparation 外，单独列索引，不硬塞进 1446.626 s 分母。

**563.063 s 是算术余量，不是 563.063 s 的未计时区间，也不是 Python CPU。** 实际未计时区间合计 380.549 s（26.31%）。已经计时的部分仍混有 Python 管理、序列化、RPC 等待、原生求解与嵌套记账。

## 2. WP-1：余量和独占账

全部 `work_result.wall_s` 求和精确复现 SearchSession.backend_s = **676.109274 s**。唯一 producer 对应的外层 dispatcher 区间合计 **777.879714 s**，二者相差 **101.770440 s**；该差包括注册/结果记账、缓存与适配管理，不可称作纯通信开销。

529 次连接逐次匹配原始请求/响应，原生 elapsed 合计 **454.317992 s**，相应 producer 合计 **488.426490 s**，差 **34.108498 s**。所有 529 次均有 producer 关联；重用 request_id 未覆盖任何记录。请求到响应采集时钟跨度也另列，不能把它和原生耗时或外层耗时相加。

主要独占子阶段：

| 阶段 | s | 口径 |
|---|---:|---|
| connection | 400.487474 | batched_search 外层，含共享调用管理 |
| atlas_connection | 112.363720 | 同上；与 connection 分列 |
| aperture_ik | 145.083857 | 客户端外层，非纯 IK |
| certification | 98.350911 | 外层 |
| candidate_intern | 57.282531 | 已计时的场景/身份管理边界 |
| placement_coverage | 50.228887 | 候选覆盖 |
| bound_target_prefilter | 40.319338 | 预筛 |
| carry_postprocess | 28.328571 | 内层区间已扣除后的独占值 |

记账合计 **207.453275 s**，只有累计/by_reason/thread_cpu 和抽样 scan 用时，没有 scan 的绝对起止。五例合计记账与已有子阶段计时的交集只能证明在 **[39.463529, 207.453275] s**；与空洞的交集在 **[0,167.989747] s**。这是每案例界限求和，比对总体直接扣减更严格，仍不是精确归因。不能把 207.45 s 再加到 1066.08 s 上。

所有 >50 ms 的空洞均落盘；每例取足覆盖 ≥95% 全部空洞时间的区间，列前/后区间、夹在其间的事件标签以及源码边界位置。为了达到 95%，也纳入必要的小于50 ms空洞。`untimed_gaps.json` 的前后 interval ID 指向 `timeline_closure.json`，不是缺字段。

最值得下一步插桩的边界（这里只归属边界，不假装已精确分开内部函数）：

- 03/1：`candidate_geometry → placement_frontier`，top-gap 集合中 **73.346 s**。
- 04/1：同边界 **66.357 s**；04/2 **25.803 s**。
- 历史 `preparation.py:184–191`：bind 后做 `region(placement)`、geometry digest、扫描 floor/upper 整层并对每点重新调用 region；该扫描在 cache 判定前。`region` 在历史 `:171–173` 计算完整 `frontier_ranking.key(... )[:3]`。
- 当前源码已包含区域分组，但主安装的 preparation/placement_coverage 尚未同步。因此不能用这些历史秒数当作新实现的收益，也不能声称全部都是同一个函数。
- 03/3：`aperture_ik → aperture_ik` 空洞 **37.057 s**；candidate_geometry 连续访问 **17.194 s**；prefilter→geometry **13.969 s**。dispatch keys、scheduler enforce_limit、generator advance 等夹在计时器外，仍需分段计时区分。
- 五例 local_pick/local_place 前后的约 0.7–1.2 s 间隔，也不是 IK 计算本身。源码位置和历史版本 SHA 在 `historical_source_anchors.json`，避免用现源码行号冒充历史代码。

## 3. WP-2：首证后收益账

| 互斥桶 | s |
|---|---:|
| improved_layout_chain | 45.699351 |
| same_layout_motion_improvement | 60.929538 |
| equal_score_or_unadopted_certificates | 128.781805 |
| higher_ranked_unfinished | 138.171004 |
| explicit_proved_rejections | 0.000000 |
| unattributed_or_scheduler_gap | **879.559372** |
| 合计 | **1253.141069** |

这里是**保守的可观察引用归属账，不是完整因果收益账**。同一 producer 只计一次；引用它的多个证书列为非加法 credit，不能反复加时。共享调用的管理耗时、无法证实路径用途的成功前缀和未定位的调度成本进入最后一桶。

关键限制：`cursor.dependencies` 把该候选历史上所有 valid 结果都加进去；认证引用的是这个累积集合。它证明“被候选保留/引用”，不能证明“这条路径直接构成最后采用的轨迹”。所以**不能把 credits 全当成有效贡献，也不能把 879.56 s 全当作浪费或可回收时间**。这是 frozen gate 4 尚未完全满足的根本原因；离线不能补造最小路径依赖。

每例 first_incumbent、每次替换、最终选择均有完整8项布局向量、六腿总时长和稳定候选 ID（完整10项比较向量），容器坐标位置、四元数、位置/转角/时长差；`<1e-9` 分数差另标噪声。布局相同的运动改善允许箱体180°朝向变体，但原始转角仍保留，不声称姿态没变。最终轨迹后处理与地图确认属于 post-search tail，未混入首证后窗口。

未完成更高排名项只按 `incomplete` 与当时的布局比较判断；STATE_CHECK_CAP、预算不足不是不可行。零“明确拒绝”只表示可计费的 WorkResult 中没有具备拒绝作用域的证明，不表示几何准入没有拒绝。

## 4. WP-3：G0 冻结就绪度

两个正式入口 `source scripts/setup/env.sh` 与 `scripts/production/run.sh` 解析到同一安装包，逐文件安装哈希一致。未执行任何节点入口。

- 全量审计 298 个 luggage_planning Python 模块。**3 个源码/安装差异**：`deploy/hardware_packing_launch.py`、`joint_operation/placement_coverage.py`、`joint_operation/preparation.py`。
- 基础清单417项，补充真实 CMake 资产映射与 elfin_description 共20项。9个工具/ULD网格由 luggage_gazebo/models 安装进 luggage_description；按真实映射 **9/9 相同**。elfin_description 的8个网格和3个URDF文件 **11/11 相同**。
- 旧备份config和ROS1 launch未安装不是活跃代码漂移。原始同路径对比的56个不相等项**不能读成56个运行时缺陷**。
- 六个 native ELF 的 build/install 全文件SHA不同，但 **6/6 GNU Build ID 相同**，RPATH差异另列。安装修改RPATH即可改变SHA，不能凭此宣布重编译缺失；同Build ID也不证明与当前所有源文件一致。
- 当前 `collision_penetration_tolerance_m.txt` 源码/安装哈希相同。历史 launch 的 `collision_margin_m=0.02` 是另一旋钮，不能用它断言1mm穿透容差已生效。
- profile相同；但profile没有显式 `operation_placement_policy=priority`，sim_world.launch 默认是 **legacy**。历史两轮靠 resolved override 使用priority。G0必须显式冻结priority/reference等参数，不能直接启动默认profile作为匹配基线。
- 原生50000状态额度、1mm策略、编译源码身份仍需完整冻结回执/安装资格，不能从静态配置存在推定运行时已加载。

G0 **not_ready**；本次没有补构建或更改默认值。

## 5. WP-4：开口上游关联

- 529/529连接原始请求及响应哈希核对；131/131 edge1 找回候选、区域、plane/outside/inside IK、原始种子和首证前后桶。
- 其中126条直接关联同次RPC；另5条沿 `shared_valid → result_id → 原始producer RPC` 找回，禁止把缓存响应改名成新调用。
- **131/131** outside/plane joints与连接端点完全一致；centre/outside种子关系保留。原始关节绕转未归一化。
- 原region trace缺 `outside_n`。补充脚本从原始 PositionConstraint 朝向/尺寸、region UV范围和三个位姿反解，131/131通过共线、法向跨度和中心一致性检查。
- 已核对历史源码：目标偏移用 endpoint tolerance，`passage_constraints(..., 2*tolerance)` 又对尺寸每侧加其入参，因此约束盒padding为4mm、endpoint tolerance为2mm。本次先前把两者误当一样的诊断断言失败保存在 supplement01/02日志；修正后131个全部通过，没有改产品容差。
- 补充两次重算一致；`identity_region_supplement.json` 按完整instance_key给出 outside_n/inside_n，不按request_id覆盖。

这仍不证明同分支连续IK存在，也没有运行直连/连续IK消融。

## 6. 验收与交付状态

| 门 | 结果 | 限定 |
|---|---|---|
| 1 输入完整性 | pass | 5 trace、529请求/响应；零覆盖 |
| 2 时间闭合 | pass | 各例/总计≤1e-6 s，区间无负值 |
| 3 空洞定位/记账 | pass（诊断范围） | ≥95%有边界/源码锚点；内部CPU与scan overlap显式保留为缺口 |
| 4 首证后/共享因果账 | **partial / blocked** | 六桶精确闭合；路径级直接依赖无法由累积cursor集合恢复 |
| 5 G0清单 | pass（盘点） | 不代表G0可运行；安装漂移/参数覆盖/原生身份另列 |
| 6 edge1关联 | pass | 131/131，含5共享结果；outside_n在补充表 |
| 7 不改产品 | pass（审计范围） | git diff src/install为空；379个安装文件复核不变；无solver/sim |
| 8 行为测试 | pass | 8/8；连续run4/run5规范化SHA一致 |

规范化 SHA：`5362a04e5e9eb9b0708db2cbdbea18c37f2dbed1319519ebeb8de6525f764e94`。这是两次确定性离线复算的AND，不测实时成功率或加速。

正式命令按计划执行：source环境后 `/usr/bin/python3 .../run_step1_offline_diag.py --out .../20261208/` 两次；`/usr/bin/python3 -m pytest .../test_step1_offline_diag.py` → **8 passed**。`PYTHONDONTWRITEBYTECODE=1`；测试禁用无关插件自动加载。额外执行只读补充与完整性核验脚本。首轮脚本序列化失败及中间结果均保留，未用重跑抹掉。

证据：`docs/status/evidence/planning_step1_diag/20261208/`，唯一文件约49.2MiB，≤50MiB；重放2引用同一份大表，旧派生输出无损归档并验回读。原历史证据未改动。产品/安装清洁并不等于整工作区干净：其他agent文档和邮箱内容保留。

## 7. 交回 reviews 的最小后续输入

按原计划，ST-1B仍为dispatch_ready=no。本次证据支持由reviews决定是否开启：

1. 给现有未计时边界添加起止及thread/process CPU，优先region筛选/完整key、work key、scheduler记账、generator advance；每项独立计时，不能只补总耗时。
2. 每次记账提供起止区间或分阶段累计可对齐的批账，保留现有资源语义。
3. 认证记录实际被采用的路径/局部分支/连接结果引用，与累积cursor保留集合分开；未采用前缀不能伪装成直接依赖。
4. 隔离干净G0安装与显式参数冻结；本轮不运行它。

这不是性能修改建议已验收，更不是50倍结论。能确定的收益上限判断仍是：管理/候选侧不能忽略；原生搜索加速不能单独覆盖这些开销；真实收益须在完整同条件准备对照中测量。
