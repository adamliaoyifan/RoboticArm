# T00-trad　传统端计时与获证可靠性

**PASS**。关探针候选获证 15/15，实际取样 15/15。下表将首次父版测量、三次探针从配对样本中分离。结论只适用于冻结场景和本次样本。

执行 [Gen2 §3.1](../plans/PLANNING_CPP_TRAJECTORY_PRS_GEN2_DECOUPLE_CUROBO_20261212.md) 和 [第一版 §2–4](../plans/PLANNING_CPP_TRAJECTORY_PRS_20261212.md)。父版 `266e2429ff1c354d9f83eef87ac73c2f09efda7b`，候选 `372d702edcba3abff546580c2ec3246c7585eb57`。双方独立干净工作树，Release，系统 Python，CPU 10/11，域 224，Atlas 关闭，归档 2.01 m，只做离线演练。固定 P0-A，认证和响应分别预留 4.30596077106893 s 与 0.05 s。无生产、计分或执行授权。

## 关探针对照

按父候、候父、父候、候父、父候逐例串行，全部样本各起新进程。每格显示获证数、中位数 [最小值，最近秩 P95 即最大值]，时间单位为秒。≤5 s 统计按实际取样，RSS 为单进程峰值。两侧均 5/5 时用未舍入中位数相除，开销上限 3%。仅用获证样本计算耗时。

|输入|父版|候选|开销|≤5 s 父 / 候|RSS MiB 父 / 候|
|---|---|---|---:|---|---|
|inputs03_seed0|5/5 · 3.625736 [3.5998, 3.7349]|5/5 · 3.659220 [3.5648, 3.7519]|+0.9235%|5/5 · 5/5|174.3 / 174.6|
|A2_seed0|5/5 · 5.277348 [5.2493, 5.3146]|5/5 · 5.309795 [5.2388, 5.4477]|+0.6148%|0/5 · 0/5|175.2 / 174.9|
|B2_seed0|5/5 · 5.342640 [5.3037, 5.4055]|5/5 · 5.483376 [5.3378, 5.5322]|+2.6342%|0/5 · 0/5|175.3 / 175.3|

三组各 12 条记录，均无缺失核心汇总。各组首个绑定、选位、路径、控制采样、原生判定和独立复核的语义摘要都一致。父版 A2 五次全部获证，未使用抖动例外。只有 inputs03 在五次内都达到 5 秒目标，A2 和 B2 仍需优化。

首测单列于 reliability.json，失败计入失败清单，未并入前表的关探针对照统计。

- inputs03_seed0 首测 3.695344 s，获证。
- A2_seed0 首测 5.242018 s，获证。
- B2_seed0 首测 5.324023 s，获证。

第二批没有失败，完整记录保存在 reliability.json。


## 开探针归因

|输入|返回 s|在线检查 s|distanceSelf s|占检查|精确调用 / 距离查询|时钟误差 s|
|---|---:|---:|---:|---:|---:|---:|
|A2_seed0|5.508852|3.663075|3.389252|92.52%|1539/9393|0|
|B2_seed0|5.387408|3.552523|3.317416|93.38%|1258/8106|0|
|inputs03_seed0|3.622283|2.003767|1.861555|92.90%|1000/5292|0|

三例各一次，独立记录前瞻、绑定、六段重定时及互斥耗时。distanceSelf 占在线检查约 93%，插桩样本不参与开销门，未推算提速。

## 证据复核

- 安装态父版 CTest 2/2、pytest 155/155，候选 2/2、181/181，零跳过。原 T00 的 173 项均保留。传统端历史证书精确复算 3/3。旧 T00 attempt02 的 72 条记录仅离线读表，GPU A2、B2 分别缺 4、5 份核心汇总，现有绑定各 1 种，缺失不会产生新绑定，也不能判完全匹配。gpu_no_success 只列两组 GPU 全失败，传统 A2 和 GPU inputs03 归入部分成功。对应 legacy_regression.json。
- 本次 S3 含首测及探针共 36 份成功收据。核对原始收发 CDR、Zstd 回读、证书 SHA-256、六段连续与原生结果、24 对工具臂杆独立复核。连续倾角上界最大 9.885684°，独立原始间距最小 44.961460 mm，最大采样间隔 9.999855 ms。在线下界 ≥2 mm，搜索 2 GiB、响应 40 MiB。最大时钟误差 0 s。
- 真实预演和回放检查了 118 份退出收据，-9 共 0 次，核心缺失 0，无残留进程。故障注入单列，父候 pytest 分别有 6、6 条模拟超时或强制退出收据。异常截断的附加析构快照共 0 份，详见 install_integrity_audit.json。
- 父版显式传统入口加载仓内桥接模块，候选改为直接调用 CPU 模型校验。已检查实际默认和传统入口的 Python 导入、子进程及原生路径，未由本任务导入 cuRobo/conda 或启动 GPU 工作进程。操作者于 2026-12-12 22:58 撤销全机独占要求，允许外部 GPU 作业并存，仍严格隔离本任务。旁路观察器在 CPU 5 采样，规划与认证固定 CPU 10/11。38 个预演批次或独立进程窗口有 3751 次采样，其中 38 个窗口观测到外部 GPU 进程，不推断外部负载对时延的因果影响。
- 首批 [attempt01](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt01/manifest.json) 保持 BLOCKED。原全机隔离口径下，第 9 个已获证样本与外部训练进程生命周期重叠，未确定实际 CUDA 操作时刻。等待中的调度器被停止，真实回放 54 份退出收据正常。首批非配对父版 A2 达到搜索截止，pytest 模拟挂起时一份辅助析构快照截断，另存完整 ready/end/teardown。开发期初测 1 项失败，子解释器纠正导入后 26/26。第二批按相同提交、两棵新工作树独立取样，未拼入任何首批数据。
- 文档发现阶段曾由通用 shell 助手加载主工作区环境。构建、控制、预演和取样均重新建立隔离环境。主仓 src、install 只比对目录 inode 并对运行路径设防，未递归读主树。P0-A、旧 T00、T01 与其他保护目录前后清单共 876107 项，变化 0 项。原始保护范围见 protected_comparison.json。
- 逐项判定见 verification.json，未通过项为 无。

## 追溯

[清单](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/manifest.json) · [原始逐次账本](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/ledger.json) · [对照](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/paired_metrics.json) · [可靠性](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/reliability.json) · [开销](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/overhead.json) · [探针归因](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/probe_attribution.json) · [保护与退出](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/install_integrity_audit.json) · [验收](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T00_trad/attempt02/verification.json)

清单 SHA-256 为 `7a7d4b8a1c1fe580eb0cde94c253a46cddb47ee08f4726e99fb184c350806084`。完整命令见各 *_ledger.jsonl，安装清单见各侧 freeze.json。final/metrics.py、verify.py 和 seal.py 依次从原始收据复核、判门和封存。
