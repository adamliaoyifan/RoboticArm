# T03 传统轨迹逐形状距离基准

本次判定为 **PASS**。离线工具从原生 S20 碰撞几何中列出实际参与查询的形状。父版和候选版的决策核心动态库 SHA-256 相同，未改变在线判断，也没有把离线耗时计作在线收益。

## 判定与范围

每次先还原已认证的原始请求和三阶段场景。对每条边按几何节点、控制点的顺序取原始六轴值，保持原有绕圈。对同一状态，一条路径调用 MoveIt 全局有符号自距离查询，另一条为每个跨物体形状对单独初始化 FCL 回调和距离结果。工作线程只在同一状态内并行。每个形状按物体 ID 和阶段内索引区分。两条路径共享模型和底层数学库，所以能检出覆盖与筛选偏差，无法发现两者共有的建模错误。

每对单独检查是否参与查询。正距离下要求最小值误差不超过 1 nm，原生最近物体对必须属于同容差的全部并列形状对。另按 2 mm 在线阈值逐点比较结果。布尔自碰撞列按运动组、场景 ACM 与触碰许可推导，只描述候选集合。其余世界几何与容差判断由正常场景检查继续执行。

|样本|阶段|状态数|精确距离对|布尔自碰撞候选对|24 对策略覆盖的形状对|出现并列最近的状态|最常见最近物体对及次数|
|---|---|---:|---:|---:|---:|---:|---|
|inputs03_seed0|空载|849|48|58|48|0|elfin_link5 / suction_panel × 849|
|inputs03_seed0|带载|3907|58|68|48|0|eef_mount_adapter / elfin_link4 × 1621|
|inputs03_seed0|释放后|374|48|58|48|0|eef_mount_adapter / elfin_link3 × 374|
|A2_seed0|空载|3909|48|58|48|0|elfin_link5 / suction_panel × 3909|
|A2_seed0|带载|5030|58|68|48|0|elfin_link5 / suction_panel × 2813|
|A2_seed0|释放后|359|48|58|48|0|eef_mount_adapter / elfin_link3 × 359|
|B2_seed0|空载|3696|48|58|48|0|elfin_link5 / suction_panel × 3696|
|B2_seed0|带载|3988|58|68|48|0|elfin_link5 / suction_panel × 3988|
|B2_seed0|释放后|360|48|58|48|0|elfin_link5 / suction_panel × 360|

每轮 1,146 个几何点与 21,326 个控制点，共 1,207,906 次有效形状对测距。五轮合计 112,360 个状态，实测最大最小距离差 1.01e-15 m。每轮判定零差异，索引、关节输入、逐对结果和最近对集合重复一致。

按每个状态的原生最近物体对计，17,015 个状态为 elfin_link5 与 suction_panel，2,940 个为 eef_mount_adapter 与 elfin_link4，2,517 个为 eef_mount_adapter 与 elfin_link3。三个输入都未观测到并列，另用人工并列及最近对切换控制验证比较器。带载附件的所有必查对都实际参与查询，未曾成为本批最近对。该频率不能作为缩减覆盖的依据。

空载和释放后，同一工具可能包含多个物理形状。带载阶段还要覆盖附件的形状对，任何后续证明都须覆盖这部分。[pair_reference.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/pair_reference.json) 保存每轮签名，[shape_metrics.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/shape_metrics.json) 列出各阶段覆盖差集、逐形状最小值、最近对计数。详见 [首轮回放清单](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/candidate/T3/proof1/manifest.json) 与 [T3_ledger.jsonl](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/T3_ledger.jsonl)。

## 历史 14 条独立回放

使用固定 P0-A 的修正请求，对六段共 252,977 个控制采样点执行安装态原生全精确审计。该项检查归档轨迹，未重新生成轨迹。拒绝与通过均逐例对照历史判定。

|历史编号|采样数|拒绝点|原始最小间距 mm|判定|历史记录的首个碰撞见证|
|---|---:|---:|---:|---|---|
|A1|4862|0|42.39046|通过|无|
|A2|24092|411|-174.14549|拒绝|elfin_link3/suction_panel at sample 8552|
|A3|16553|2938|-81.82947|拒绝|elfin_link3/mid360_mount_frame at sample 930|
|A4|29032|2745|-187.05573|拒绝|eef_mount_adapter/elfin_link3 at sample 692|
|A5|6206|1905|-141.61698|拒绝|eef_mount_adapter/elfin_link3 at sample 491|
|A6|13018|0|39.19149|通过|无|
|A7|30628|2762|-166.73393|拒绝|elfin_link3/eef_mount_adapter at sample 7761|
|A8|10363|2238|-76.25248|拒绝|elfin_link3/eef_mount_adapter at sample 1117|
|B1|5273|0|34.47137|通过|无|
|B2|28923|2150|-271.02124|拒绝|suction_panel/elfin_link3 at sample 2090|
|B3|17815|0|6.28687|通过|无|
|B4|29198|5411|-168.85456|拒绝|elfin_link3/camera_link at sample 3119|
|B5|19607|3192|-311.81853|拒绝|elfin_link3/eef_mount_adapter at sample 1780|
|B6|17407|0|11.76985|通过|无|

轨迹拒绝以逐点有效性与原始间距共同裁决。碰撞见证取自原始历史审计，真实复核保留各段最小间距和无效点数。见 [historical/manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/historical/manifest.json)。

## 计时与控制

父版 `e84129dcdf82c091f9b2d0479db2648b98e52841`，候版 `0d5cfff2d69eed74d8a006cd7dff5a870567252e`。构建和取样时两侧工作树均干净。系统 Python、Humble、CPU 10/11、域 224、历史 2.01 m、Atlas 关闭。未进行 cuRobo 对比、部署或 WP-M3 计分。

安装态 CTest 和 pytest 分别通过 parent 2 和 227 项、candidate 2 和 232 项。默认入口预演独立于计时样本。逐输入首测另存，五对交替顺序为父候、候父、父候、候父、父候。最近秩 P95 对五个样本取最大值。每个样本都须在 10 秒内返回，五次全成功的输入还要求候版中位数不超过父版的 1.05 倍。

|入口与输入|父版中位 s|候版中位 s|候版范围 s|候版 P95 s|中位数比|获证 父/候|候版 ≤5 s|最大 RSS MiB 父/候|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|traditional/inputs03_seed0|3.5027|3.5150|3.4917–3.5242|3.5242|1.0035|5/5|5/5|174.6/174.6|
|traditional/A2_seed0|5.1177|5.1051|5.0972–5.1320|5.1320|0.9975|5/5|0/5|175.3/174.9|
|traditional/B2_seed0|5.1779|5.1792|5.1633–5.1952|5.1952|1.0003|5/5|0/5|175.1/175.3|

端到端计时包括读取请求直至持久化可消费结果。独立复核另计，失败返回不算加速。数据见 [paired_metrics.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/paired_metrics.json)、[latency_attribution.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/latency_attribution.json)、[audit_details.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/audit_details.json)。

命令行程序整文件哈希不同，两侧代码段散列相同，详见 [latency_attribution.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/latency_attribution.json)。

原始场景的默认豁免、显式豁免、载荷装卸、重复形状、顺序变化、最近对切换、并列及遗漏控制均由安装态执行。预演在父版安装之外另用同一核心库对比单、双线程 24 个见证点，逐形状值相同。正式五轮按状态串行，每个状态的独立形状对由两个线程分担。首次链接重复指定 MoveIt FCL 库失败，已改用原有导出依赖。第一次控制中，显式矩阵项掩盖默认豁免，导致离线参考程序错误接收。修复为先调用原有 SceneOwner 原始消息校验，再构造独立距离场景。保留 [链接记录](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/dev/build_failure01/build.log)、[失败控制](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/dev/controls_failure01/pytest.xml)、[最终控制](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/candidate/pytest.xml)。

## 安全、隔离与证据

S3 配对及首测成功样本的最大连续倾角上界 9.885684°，最小独立工具臂杆间距 44.96146 mm，六段最大采样间隔 9.999855 ms，最大计时闭合误差 0 s。固定 P0-A 验证器，在线距离门槛 2 mm，独立原始有符号间距门槛 0 m。认证请求与响应按原始字节拼接核验 SHA-256。搜索上限 2 GiB，响应上限 40 MiB。

真实运行留存 109 份退出收据，强制退出 0，任务残留 0。故障注入另列。保护清单按文件哈希和时间戳核对，主仓 src 与 install 只检查根 inode 和运行时路径。CPU 负载在启动前采集，外部 GPU 进程仅作旁路观测，不能据此单独归因。

详见 [verification.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/verification.json)、[identity.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/identity.json)、[install_integrity_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/install_integrity_audit.json)、[protected_comparison.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/protected_comparison.json)、[gpu_coverage.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/gpu_coverage.json)、[manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T03/attempt01/manifest.json)。清单 SHA-256 为 `de6c5815eec51d2f7e2d443de6bbf3dde147883cb69fe40bcee39302c60e7b99`。
