# G11 准入瓶颈：工程定位、必要优化与离线验证

任务 Q-20261121-6 / ADMISSION-ROOT-REPAIR，计划 `c9166c7a04c8c1b8061fd3297919cce2098a38d8`，工程起点 `847516f7b7297bb74703e610f95badfbb61e02f4`。范围为八小时内定位当前准入瓶颈并实施有证据的必要优化；不包含新 live、评分、容量或成功率认证。原历史判定不变。

## 结论与证据边界

1. **准入拒绝有两个可以并存的来源，不能合并成“surface 错了”。** 最低层传感器命中通过原生体素转换产生 2cm 上表面；与此同时，名义箱体合法的真实候选，其释放包络仍与 453 个 unknown 体素相交。后者与该候选的 occupied 相交数为零。删除近地命中不等于得到可用放置空间。
2. **既有“候选遗漏40.4%”结论不被本次同链重放支持。** 原请求产生的22个有向名义姿态与 accounting 的22个逐身份一致，16个 frontier cursor 均耗尽。352个 bound 分支、14800个 frontier check、384条 release-reason 行是不同单位；384=352+32，不能直接相减推断漏候选。
3. **已证实且已修复的产品计算浪费：** 同一固定地图上切换抓取绑定时重复构造支撑前缀表，并逐分支反复解析同一地图记录。现在只在同一 surface 对象内复用支撑预处理，并缓存固定 map revision。所有15152条归档判定保持一致；没有放宽 unknown、occupied、支撑比、释放间隙或包络。
4. **物理来源仍有边界：** 已找到与全部8个底层 occupied 格兼容的归档实测 LiDAR 命中；这不是唯一历史更新归因，也不能证明它们是平地、凸起或标定误差。新 free 政策尚无足够物理依据，因此没有上线清格、NaN/Inf→free、自动地板豁免或仿真几何先验。

这次完成的是可复现诊断和保持安全语义的必要工程优化，不是让 G11 快照“变成通过”。

## 输入身份与方法

归档来源：`docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1/`；原运行产品版本 `2ec2adb9dec8e15d441216e1e5ae19ef4bcd3822`。实际 admission store 位于其 `runtime/prepare/admission/aa39427f698f82cdc47f71abd9651da4ab2dcf214dfa0f3625a7ee73f78847e0/`。

- 快照：`98820fb5415f9b77e0cf5f320f1ecdf7961f97b0e69ffd0514511650bfe8b038`。
- 实测箱 WDH：`[0.49623808289802623, 0.3673768238751766, 0.2471495451850117]` m；不是箱型目录尺寸。
- 地图75×99×74，分辨率0.02m，container-absolute floor=0.53、ceiling=2.01，内部高度1.48m。
- 变换来自归档 `world_from_container`：平移 `[-1.5,0.6,0]`，不混用当前部署场景平移。
- 原运行地图、raw/masked 点云、acquisition-stamped TF、receipt、真实 attachment 与测得 hull 是事实输入。没有查询 Gazebo GT、模型状态、碰撞网格、未来箱序或仿真箱库。控制 fixture 与改图反事实明确独立，不充当实测事实。

`test_admission_audit.py` 的八类实际 replay CLI 控制覆盖合法 accepted、墙外、unknown、occupied、错误地图身份、缺变换、重复旋转、释放/落稳混淆；同时核对退出码、结果状态与具名规则。审计 CLI 另经 `scripts/validation/gate_controls.py` 的健康/重复键/非数值键三项控制。失败调用不作为负控成功；部分矩阵有未尝试编码和非零退出。

原生 offline CLI 先出现不能正确处理 LiDAR XYZ/terminal 的反例，补齐序列化后以真实 C++ 更新和 surface 路径验证。该问题属于离线重放输入适配，不是原 G11 ROS 运行的根因。所有失败尝试及其日志保留。

## 命中、量化和真正未确认的部分

`trace_measured_hits.py` 读取六个已有 SQLite bag，以归档 TF 将传感器点转换到容器；`measured_hit_trace_typed_epoch.json` 保存输入引用、匹配条件和各格结果。1462个唯一点云、52332334个有限点、1099帧兼容 INTEGRATED receipt。第一版 epoch 类型比较错误的结果保留于 `measured_hit_trace.json`，修正结果另存，不覆盖。

最低层共8个 occupied 格。7个仅底层占据的列，其兼容命中高于配置地板约0.03–0.58mm；第8格 `(73,48,0)` 约7.83mm，且该列还有高层占据，surface 高度为1.46m，不能将它当作第8个仅2cm高的障碍列。

`native_measured_hits_01/summary.json`：8格×两种端点离散设置，共16个原生隔离控制，均复现底层 occupied 和2cm体素上表面。独立控制还验证 exact-floor、底层格内部命中、抬高到第二层，确认这是体素保守上表面公式，不能反推实际物高。地板附近平面拟合只是按高度筛选后的描述性统计，不能作为已知空地板标定。

`floor_counterfactuals/` 冻结4个真实绑定，对副本进行明确标为假设的干预：

| 干预 | 样本对 | accepted | 允许的解释 |
|---|---:|---:|---|
| 八格改为unknown | 58708 | 0 | 抑制命中仍不能授权free |
| 八格假设为free | 58708 | 173 | 一部分位置×绑定受这些格影响；173不是容量，也不是实测合法位置数 |

这些反事实没有修改在线地图或原快照，不授予“可清格”结论。

## 精确有限域与真实包络

`audit_placement_admission.py` 使用同一 `SelectedPoseAdmission`，冻结全精度点键和完整绑定身份；保留 exact quaternion，不粗舍入连续精化坐标。结果矩阵 `verdicts.npz` 可无损还原每个点×绑定的原因，65535只表示未尝试。

| 域 | 点键 | 绑定 | 实际调用 | accepted |
|---|---:|---:|---:|---:|
| 原格中心+半格偏移 | 14677 | 128 | 1878656 | 0 |
| 特定释放unknown中心附近，±2cm、1mm采样 | 1681 | 64 | 107584 | 0 |

网格域 SHA `3470fd0a14cb26e5224abef3703361039c2b5edeccc291fad78129d9ccd9b76a`。全部样本结果已保存，无未尝试项；完整仅指这两个显式离散域，不证明连续空间无解、机器人不可达或ULD满。早期生成器发现约3066万配对规模后没有执行，过大域保留；不将它计为已扫完。

网格域原因：outside_hull=1192448，volume_unknown=545600，edge_occupied_overlap=139648，release_envelope_outside_hull=896，release_envelope_volume_unknown=64。这是首失败标签分布，不是独立因果贡献；靠墙样本的名义越界不能定位Z错误。

`release_blockers/summary.json` 保存一个真实绑定：settled中心约 `(-0.395,-0.635,0.653575)`，名义支撑比1.0、无支撑穿透，释放gap0.05m、实际margin `[0.02,0.02,0]`。使用归档真实包络方位矩阵并通过名义角点包含不变量，独立几何交集得到unknown453、occupied0。图见 `release_blockers/measured_release_blockers.png`；图只支持这个绑定的几何，不证明整条机械臂路线。

## 生产枚举和性能

`nominal_chain_replay/` 从归档请求CDR重走公开 `placement_query`。开始重放时11个相关kernel文件与G11 build receipt字节一致，见 `kernel_identity.json`。16812次名义枚举产生22个可行有向姿态，和22个台账姿态集合全等；frontier共14800次检查、pending=0。身份连接保存为JSONL，384条release行明确连接到352 bound+32 frontier生产者。

归档计时 whole_preparation=48.4278s，placement_frontier=42.6618s，bound_admission=1.8198s。这些是嵌套阶段，不能相加充当总耗时。没有机械臂执行，不能给carry或全周期收益结论。

同一512条归档、相同采集开关、各运行一次的受控profile：

| 指标 | 修改前 | 修改后 |
|---|---:|---:|
| captured bound consumer用时 | 1.1178s | 0.5274s |
| HorizontalContactSupport构造次数 | 353 | 1 |

这不是成功率测量或历史prepare加速百分比。优化后完整15152条原顺序重放判定一致；另有512条完整capture输入和expected内容一致对照，时间戳不参与比较。见 `bound_all_records_after_capture/`、`capture_equivalence.json`。

维护边界：复用所有权在 `BoundPlacementAdmission` 的单次冻结快照内；`SelectedPoseAdmission` 拒绝不同surface对象，即便数组内容相同。查询仍包含footprint、bottom和threshold；原32层缓存上限保留。不引入跨请求全局cache、不增加动作、不扩大搜索额度。地图变化必须重新构造拥有者；未来若允许原地修改surface，必须先改变这条不可变快照契约，不能沿用当前缓存。

## 验证、资源与偏差

最终220项定向测试全部通过，15包构建成功，install287/287通过（新模块含import与字节检查），构建期间源文件漂移为零。产品提交 `16769c75cd68f25bb17417f1753bd3cee4e9494b`；构建仍包含基线已存在的他人dirty源字节，完整身份绑定在manifest，不宣称干净checkout与整个受测树相同。最终结果由 `summary.json`、`completion_audit.json`、`resource_ledger.json` 与对应 `commands/*/result.json` 绑定；正式最终版本构建/测试见这些机器文件，不将中途build01/02当作最终身份。

已执行的针对性回归219项通过；新增支撑负控矩阵另通过，不能直接相加重复计数。原生CTest11/11通过。生产build02的15包成功、install285/285通过；最终构建已包含新增审计模块的安装检查。

**资源偏差不追认：** 既有原生回归套件内部至少两组24×10次写入，连同另一单次写入，已超过计划256次原生采集额度。内部有并发测试，不能声明全程严格两worker。准入大域调用有精确profile，部分早期小测试/子进程未全局计数，故只能给已核实下界，不能声明精确总量或完整证明250万上限。未发生live或评分重试；不以这些事实抵消资源偏差。后续采用拥有者统一计数或选择有界用例，而不是重跑本次大套件。

历史脚本保存边界：当前全部工程程序和多版本输入保存于 `program_objects/`、`program_captures.jsonl`；原始大域生成器改写前的源码未完整保存，只有生成结果/输入/后继版本，该次没有执行扫描。不得声称所有历史程序均可逐字还原。生产构建前后源身份来自各自manifest；旧版本仅在SHA核实相等时恢复。

工作树原有他人修改未纳入本次产品提交。仓库全局 `git diff --check` 有六个既有discuss文件的EOF空行问题，须逐文件列入最终审计；不改写他人历史记录来制造全绿。agent contract独立检查通过。

## 后续优化顺序与实机可行的缺件

1. **先取得可区分物理来源的证据。** 对对应容器地板区域进行独立空场检查/测量，绑定容器、机器人、传感器外参和不确定度；与raw点、acquisition TF、point index、配置、receipt及服务器cell更新前后状态连接。未知是否空的区域不能用于地板标定。没有这些输入，只能保持“兼容近地回波”，不能确定凸起/平地/标定误差。
2. **再评估证据政策。** 若经独立资格化证明是已知结构回波，分类应归属传感器/几何证据生产者，保留原点和分类置信/失效身份；现有terminal语义只不写cargo hit，不会清掉终点unknown。要得到free必须另外证明可通行体积，不能把terminal开关当清空开关。真实凸起应避让；不自动缩安全包络。
3. **观测增强按真实释放/全臂需求选视角。** 用当前箱实测绑定定位未知阻挡体积，优先重选现有授权视角；预测可见只用于排序，实际观测才能改变地图。先离线/非计分验证目标和碰撞守卫，预算和额外动作须在新计划中明示；不保证更多观测一定能看到被遮挡空间。
4. **最后新代冻结和验收。** 当前工程没有授权live；后续先非计分接线/采集预演，再单箱全周期，之后original3和混合序。g10 connection预算与g11直连仍live not_evaluated。未先得到合法候选时不消耗该段性能验收；不得写容量、密度或可靠性提升结论。

共性预防已写入 `.agents/skills/elfin-regression-closure/SKILL.md`：先连接生产者身份和集合单位、保留精确域逐对判定、分开体素上表面与物理测量、分开抑制命中与授权free、不能将首失败标签当唯一根因。

物理补采的字段、竞争解释、控制及失效语义见 `FIELD_EVIDENCE_REQUIREMENTS.md`。

全局diff的既有EOF空行涉及：`docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md`、`2026-11-18_1357_post-refactor-acceptance-claude-g3.md`、`2026-11-20_1443_g4-repair-acceptance-claude-g5.md`、`2026-11-21_0011_g9-view-provenance-claude.md`、`2026-11-21_1204_g10-local-check-claude.md`、`2026-11-21_1831_g11-candidate-coverage-claude.md`（后五个均在同一discuss目录）。本次拥有者文件的diff单独检查。
