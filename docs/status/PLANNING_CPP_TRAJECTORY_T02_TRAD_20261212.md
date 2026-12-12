# T02-trad　D14 共享入口与接触提案截止审计

**BLOCKED，待复核。** 显式传统入口通过 S3 的 R 门并保住原 12 个获证样本。默认入口 inputs03 中位开销 5.6809%，超出 5% 上限。两入口首次求解前的完整端点记录在 14 个输入上均不同。对已发证轨迹额外复算后，旧默认入口的载荷包络在穿口采样处出现负余量。候选保留在独立工作树，主线停于 T00 的 `01cff1c0`。没有开始 T03。

[Gen2 §3.2](../plans/PLANNING_CPP_TRAJECTORY_PRS_GEN2_DECOUPLE_CUROBO_20261212.md) 与 [第一版 §2–4](../plans/PLANNING_CPP_TRAJECTORY_PRS_20261212.md) 约束本批。计划版本 `266e2429`，取样跨 12 月 12 日至 13 日，目录沿用 20261212。父版 `01cff1c03b59a1bccd495013d554258234b25f81` 和候选 `3776789d9a05b3d7421c12fc22d2ec5d26178e9d` 分别在独立 worktree 干净构建。使用 [T01 已核准收据](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T01/review01/manifest.json)，对应提交 `07302460`。只读复核旧记录，没有重跑 T01。

## 本批做了什么

- 从 T01 引入独立尺寸夹具，沿用同一安装态决策入口、候选约束、认证与离线复核。默认请求继续读原观测。D14 模拟单个完整可见的平整顶面，每次只放入一个独立输入，结论不能外推为连续装箱成功率。
- 对实际决策输入、箱体、载荷、模型、关节、地图、支撑、开口、抓取质量收据及固定配置计算身份。剔除时钟、输出路径与求解器路由，显式入口另行校验模型绑定。没有把既有获胜路径传入决策。
- 接触提案 RPC 抛出超时或到达截止后返回时，保存提案请求、场景与观测、阶段时钟、失败原因和发布完成收据。标记 `decision_started=false`、`certificate_rpc_started=false`，不虚构核心汇总或不可行结论。
- 每侧 CTest 2/2，安装态 pytest 父版 181/181，候选 226/226，均零跳过。T01 的 27 项全部保留，新增 14 组逐字段篡改和 4 组超时控制。后者使用受控异常或模拟迟到时钟，覆盖默认和显式入口，计时闭合误差为 0。见 [负例原件索引](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/contact_deadline_controls.json)。

## S3 关探针对照

父版首测 6 次单列，均获证。每个入口逐场景五对，顺序为父候、候父、父候、候父、父候，独立进程，60/60 获证。按全部原值判每个场景的中位时间比 ≤1.05。下表单位为秒，括号内为最小值至最近秩 P95，本批每组五次所以 P95 为最大值。每行两侧各 5/5，RSS 和所有退出码见 [原值](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/paired_metrics.json)。

|入口|场景|父版中位 [范围]|候选中位 [范围]|变化|候选 ≤5 s|R|
|---|---|---|---|---:|---:|---|
|default|inputs03_seed0|3.640674 [3.504, 4.685]|3.847497 [3.515, 4.390]|+5.6809%|5/5|BLOCKED|
|default|A2_seed0|5.178275 [5.108, 5.583]|5.211324 [5.083, 5.773]|+0.6382%|0/5|PASS|
|default|B2_seed0|5.345820 [5.266, 6.105]|5.418010 [5.365, 5.763]|+1.3504%|0/5|PASS|
|traditional|inputs03_seed0|3.761456 [3.674, 4.143]|3.699326 [3.581, 3.896]|-1.6517%|5/5|PASS|
|traditional|A2_seed0|5.492371 [5.290, 5.972]|5.326344 [5.278, 6.562]|-3.0229%|0/5|PASS|
|traditional|B2_seed0|5.468063 [5.314, 5.866]|5.596076 [5.364, 6.295]|+2.3411%|0/5|PASS|

**默认 inputs03 超限 24.790 ms。** 门限 3.822707 s。父版中位样本来自第 5 对，候选来自第 4 对，实际差 206.824 ms。两条原始记录相减，主要差额为在线检查 +93.831 ms、响应 +76.345 ms、其余残差 +23.282 ms，输入只增加 3.680 ms。两条记录的差额不能作为各阶段稳定增量。候选在 3/5 个配对中较快，配对差中位数为 −125.598 ms，此数仅作波动诊断，未替代冻结判据。

各场景同入口的输入、首个绑定、几何路径、控制采样、认证判定、独立间距与倾角语义摘要均一致。两份 libdecision_core.so 的 SHA-256 相同，decision_core_cli 文件 SHA 不同，.text 节转储 SHA 相同。数据不足以单独归因到夹具、求解器或外部负载。详见 [中位样本分解](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/latency_attribution.json)。

## D14 逐箱结果

两个入口均有 14/14 份完整收据，均保留原有 12 个获证样本。默认 5/14、显式 3/14 在 5 秒内获证。最长分别为 6.324450 s 和 6.770870 s。D4 固定为 A01、A10、B01、B05，见 [显式起点](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/D4_baseline.json)。表中“前序尝试”包含首次实际轨迹合成的那次尝试，先默认后显式。间距为认证采样上的开口平面包络余量，单位 mm。未获证的两个输入没有可复核的成功轨迹。

|输入|尺寸 W×D×H mm|默认 s|显式 s|原生结果|前序尝试|默认余量|显式余量|
|---|---|---:|---:|---|---|---:|---:|
|A01|523×337×226|5.953272|4.466759|获证|1 / 2|-0.5942|1.3997|
|A02|567×319×277|6.324450|5.584241|获证|1 / 1|-0.5177|49.3665|
|A03|564×354×310|5.905904|4.692345|获证|1 / 1|-0.5669|49.5894|
|A04|526×391×236|5.090895|5.412918|获证|1 / 1|-0.5750|49.6357|
|A05|412×389×266|4.378534|5.004451|获证|4 / 8|-0.2064|49.6310|
|A06|455×386×236|4.615243|4.989830|获证|1 / 1|-0.3314|49.5818|
|A07|474×374×302|4.452030|5.364250|获证|4 / 8|-0.3499|49.3327|
|A08|467×390×274|5.120988|5.662340|获证|4 / 8|-0.3467|49.3417|
|A09|560×405×232|5.060155|6.135340|获证|1 / 1|-0.5428|49.3542|
|A10|554×352×323|5.218620|6.770870|获证|52 / 104|-0.5648|49.6092|
|B01|450×730×300|4.783208|5.048177|获证|1 / 1|-0.4924|49.5015|
|B02|420×680×270|5.795569|5.782051|搜索截止|10 / 20|未评估|未评估|
|B03|400×630×250|4.603157|6.080145|获证|1 / 1|-0.3223|49.5268|
|B05|370×580×240|5.791323|5.770438|搜索截止|2 / 4|未评估|未评估|

B02 和 B05 两个入口的认证 RPC 均未启动。显式 B02 共 92 次尝试，86 次端点失败、5 次带载工具臂杆裕量不足、1 次提起阶段截止。显式 B05 共 32 次，25 次端点失败、4 次带载场景碰撞、2 次带载工具臂杆裕量不足、1 次搬运阶段截止。只证明本次有限预算未获证。详见 [默认](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/default_D14.json)、[显式](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/traditional_D14.json) 的 failed_stages 和每箱 core_result.json。

## 为什么端点一致性未通过

**直接观测。** T01 与新默认 14/14 身份、可见尝试和首个求解之前的端点完全一致。新默认与显式的 14 组决策输入身份相同，首个箱位和抓取、按首次出现去重的绑定顺序、前三个端点（接近、抓取、抬升）均一致。14/14 的首次差异出现在首次尝试的第 4 个端点，完整的预筛记录相同数为 0/14。A01 的第 4 个端点从越过底座变为穿口或放置入口。另有同名端点的数值差异，A10 的前序尝试从 52 增到 104。12 个共同成功的放置位姿和 box_from_tool 均一致。这些相等项不能抵消端点和路径差异。[逐项比较](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/endpoint_and_crossing.json) 保留首个差异的原始值与索引。

**源码机制。** [joint_planner.cpp](../../src/luggage_decision_core/src/joint_planner.cpp#L166) 在显式 motion 模式优先尝试 50 mm、2 mm 两档内缩，并据此构造路径和预筛端点。旧默认入口跳过两档内缩。[route.cpp](../../src/luggage_decision_core/src/route.cpp#L302) 在设置 motion 且进入第 4 段时调用 [check_opening_crossing](../../src/luggage_decision_core/src/motion_port.cpp#L16)。该分流早于 T02。本批未改变 C++ 路径或生产默认。T02 没有证明两入口在求解前完全一致。

## 原生证书与独立穿口复核

**显式入口。** S3 的载荷包络最小穿口余量依次为 49.640、49.367、49.511 mm。D14 获证 12 例中 A01 最小，约 1.400 mm，其余 11 个在 49.33–49.64 mm。基于实际 CDR 的独立 FK 与显式 C++ 见证相交采样数一致，余量差 ≤1e−8 m。穿口余量和 24 对工具臂杆间距适用各自的判据。

**旧默认入口。** S3 父候两边均出现负余量，依次为 −0.320、−0.518、−0.507 mm。12 个 D14 获证样本也均出现负余量，最小 −0.594 mm。逐箱核对旧 T01 与本次默认的搬运采样、附着场景、变换和 URDF 摘要，12/12 相同。[默认预演对照](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/preflight_identity.json) 还确认 T00、T02 两侧的默认预演与默认 S3 inputs03 对应数据一致。T00 的显式 S3 计时结果保持原判，不能由此给默认入口额外签发穿口合格结论。

**复算方法和局限。** 使用认证请求的第 4 段原始关节采样、URDF、实际附着体位姿与尺寸，转到冻结开口系，对每个与平面相交的包络计算两轴边缘最小余量，并校验首末分别在平面两侧。负值表示该包络超出规定开口。没有证据证明实物已撞壁，也没有做连续世界扫掠证明。已保留原生获证记录，同时将默认穿口复核判为未通过。首次汇总脚本假定默认有 opening_crossing，随后在 A01 发现真实负值。两次错误均有日志。复核沿用 T01 的底座间距与原生判定，另列穿口结果，未删掉失败或重跑样本。

## 安全、隔离与交付

- P0-A 固定安装，历史 2.01 m、Atlas 关闭、域 224、CPU 10/11、系统 Python、两线程上限。10 s 绝对上限，认证预留 4.30596077106893 s、响应预留 0.05 s，搜索 2 GiB、响应 40 MiB。未改 ACM、认证器、搜索配置、预算、默认策略或生产资产。
- 成功样本验证六段原始 CDR、Zstd 回读、原始收发拼接 SHA、样本连续、倾角和独立 24 对间距。S3 含首测 66 份，独立最小 44.961 mm、连续倾角上界最大 9.963916°、最大采样间隔 9.999855 ms。显式 D14 获证集依次为 41.127 mm、9.991290°、9.999743 ms。默认 D14 获证集为 41.619 mm、9.946794°、10.000000 ms。在线工具臂杆下界 ≥2 mm，独立原始间距 ≥0 m。失败样本不计成功。
- 用户取消全机 GPU 独占要求，保留本任务隔离。96 个预演批次和测量窗口记录到外部 GPU 进程。旁路采样使用 CPU 5。未由本任务加载 cuRobo/conda 或启动 GPU worker。288 份真实进程退出收据，−9 为 0，残留 0。两侧 pytest 故障注入各 7 条强制退出单独核算。前后保护清单 887,919 项无变化。主仓 src 与 install 未递归读取，用目录 inode 和进程路径审计。初期文档发现曾由通用 shell 加载主工作区环境，正式构建和测试均使用清空后重建的隔离环境。
- 开发期合并错误和父版安装前缀拒绝保存在 dev/unit01.log 和 dev/unit02.log，安装态已全部通过。离线评估脚本首版问题与修正分别见 metrics.log、size_verify_default01.log、dev/deltas_first.py 及 final/。原始 S3 和 D14 均未重跑。
- 证据入口为 [manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/manifest.json)，SHA-256 为 `24c1b76093371d064b69b2800fd26b8e95bd3c181b8af42c78ceba94efbc92e5`。见 [判定](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/verification.json)、[D14 对照](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/size_bridge.json)、[安装与退出](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/install_integrity_audit.json)、[资源观测](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/gpu_coverage.json)、[保护树](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/protected_comparison.json)。每箱目录保存输入、质量收据、尝试及证书或失败现场，offline_checks 保存各采样包络。原始命令见各阶段的 *_ledger.jsonl。

本批停在复核点。建议先裁决默认入口与显式入口是否应共用同一穿口引导和见证，再单独处理性能验收。没有将旧默认的负余量当作可接受误差，也没有把显式入口的安全检查撤掉。
