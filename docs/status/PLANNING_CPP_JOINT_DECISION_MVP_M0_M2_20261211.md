# C++ 联合决策 MVP：WP-M0–M2 实现与验收

- 验收日期：2026-12-12（冻结任务/证据批次仍为 20261211）
- worktree：`/tmp/elfin-planning-cpp-mvp`
- 分支：`feat/planning-cpp-joint-mvp-20261211`
- 基线：`19ffede684afc995872d319f99d9caef1cab46eb`
- 实现提交：`858d8ba3`；最终被测提交：`e7732355ebf35c81c7bc4cdfb858158b230e7730`
- 权威计划：`docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_20261211.md` 及同名 `_INPUTS_20261211.json`，未修改门禁。
- 证据根：`/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt01/`，下文路径均相对此根。

## 验收结论与范围

**本阶段 G0-M、G1-M（M1–M10）及非计分接线/六段运动夹具演练通过。WP-M3 未启动，G2-M 与生产准入均为 `not_evaluated`。**

必须同时披露：真实 `inputs03_seed0` 的非计分开发诊断仍为 **BLOCKED**，在保留原生认证余量的搜索期限内未形成完整六段方案。下面的约 1.07 s 来自显式的微小载荷运动夹具，不能外推为真实货舱或十箱任务已经满足 10 s。本阶段没有成功率、装载率或多箱性能结论。

最终安装态结果：`pytest 92 passed / 0 failed`，`ctest 1/1`，安装目录内的 C++ 控制程序通过。最终测试在干净提交 `e7732355` 上运行；之后只提交本报告与证据索引。参考 `implementation_freeze02.json`、`wp_m2/final_suite02.json`、`wp_m2/final_controls02.xml`、`verification.json`。

## 实现内容

| 工作包 | 已实现边界 |
|---|---|
| WP-M0 | 安装态 `cpp_joint_shadow`；55 项冻结源文件 SHA 校验；五个单场景原始输入恢复；五箱可见缓冲、不可逆提交与两套独立状态；实际 CDR 裁判；逐箱 fsync 与 Zstd 无损存储；B0 倾角诊断计数 |
| WP-M1 | 新包 `luggage_decision_core`；容器绝对坐标区域生成、四个有向 yaw、完整取放抓取绑定；depth=3/beam=8 的五箱前瞻；模型只加载一次；世界对象增量更新和不可变 phase views；ACM/default/附件/TF/模型/观测身份校验 |
| WP-M2 | 确定性显式多初值数值 IK；任务空间投影生成载箱动作；空载有限备选连接；箱体 10° 保守区间证明；六段 quintic 原始关节插值与 ≤10 ms 采样；唯一绝对 deadline、停止线程后调用 pinned P0-A 认证；独立 FK/倾角/FCL/证书裁判 |

Python 保留冻结夹具恢复、既有观测接触质量判定、编排和报表；候选位置枚举、抓取提案、前瞻及 IK/运动计算在 C++。未改旧产品源码或默认入口。`--phase score` 明确拒绝，未创建控制器执行入口。

配置身份见新包 `config/search_config.json` 与 `implementation_freeze02.json`。静态模型启动不计入单请求时限；输入解码、接触判定、场景更新、C++ 搜索、认证、响应构造和逐箱发布均计入。独立离线复核另行计时，不提供隐藏的规划计算。

## G0-M：隔离、身份、捕获与退出

- 仅构建新包；构建目录为 `build-cpp-joint-mvp` / `install-cpp-joint-mvp` / `log-cpp-joint-mvp`。最终构建成功，安装 Python 源码逐文件 SHA 一致。
- source 顺序为 `/opt/ros/humble` → 只读 `install-p0a-closed` → 新 overlay；实际 ament 前缀分别指向 P0A 的 description/planning 与新包。CPU 10/11、domain 224、`/usr/bin/python3`、`PYTHONNOUSERSITE=1`；Atlas/Gazebo/实机均未启动。
- 输入身份、错误 overlay、声明/实际 domain 不符、启动坏模型、缺失服务、捕获丢失/篡改、正常退出和真实超时均有安装态正负控制。健康发现由完整六段服务演练覆盖。
- 最终 C++ 子进程由父进程在发出终止信号前采集 end 路径，修复早期仅依赖子进程 atexit 的缺口。坏模型启动即退出的负例明确记录无 live end 边界，不冒充健康启动。最终控制/演练/审计的 owned teardown 全部完成，任务残留进程为 0。
- 进程地图/模块/环境扫描未发现主仓 `src/` 或 `install/` 导入。安装 SHA、运行路径与退出收据见 `install_integrity_audit.json`。

**保护树变化归因：** 779,793 项初始记录与结束快照比较有 69 项全局差异，全部位于主仓 `src/`：31 个文件与并行主仓提交 `4a1f5a0e` 的前后 Git blob 精确一致，25 项 Python 缓存及 13 项目录元数据变化另列。未回滚这些并行工作；缓存没有独立写者身份，不能把全局比较称为零变化。本任务源码写入范围与运行导入证据支持 `task_src_delta=0`。主仓 install、旧工作树源码/各隔离安装、P0A_base 和历史证据均为 0 变化。原始比较及归因分别保存在 `protected_comparison.json`、`protected_change_attribution.json`。

## G1-M：M1–M10 行为控制

| 门禁 | 结果 | 实际覆盖/证据 |
|---|---|---|
| M1 | PASS | container/world 变换；WDH/DWH 与 0/90/180/270°；非法翻面/尺寸/身份/接触拒绝；五个冻结单场景恢复；contact offset 与完整 binding |
| M2 | PASS | 原生障碍物使中心抓取失败；合法偏置在取、放两端成功，保持同一 binding；`test_joint_grasp_controls.py` |
| M3 | PASS | 底层、上层、上层源不遮蔽底层、支撑空洞、未知/遮挡/越界、窄缝偏置、既有箱不可移动；三个冻结场景输出的 16/48/192 个绑定全部通过旧准入，共 256/256 |
| M4 | PASS | 安装 C++：9.9°/10.0°通过、10.1°拒绝，端点合格但中段越界拒绝，非零 tool-box 旋转；独立 Python FK 区间证明 |
| M5 | PASS | 同输入/seed 顺序重复一致；相差 2π 的合法原始关节备选原样保留；失败后下一合法请求仍成功；世界坐标 Jacobian 有限差分 |
| M6 | PASS | 世界对象、ACM 显式/default、附件、TF、观测身份改变均失效；模型/线缆篡改拒绝；复用与新进程全重建判定一致；无调用方可变别名 |
| M7 | PASS | 受控时钟、线程停止/join、迟到证书拒绝、2 GiB 记账拒绝与释放；真实 ROS 挂起和暂停 C++ 进程超时清理；无认证不输出 PLAN_READY |
| M8 | PASS | 只见五箱、补箱顺序、非 FIFO 选择、未到达/重复箱拒绝；假想状态不污染原始场景；双对照缓冲相互独立 |
| M9 | PASS | pinned P0-A C1–C5 等效控制；7 边界旧/default ACM 拒绝；历史 14 条精确 9 拒/5 通；轨迹/scene/模型/原始字节改变使旧证书无效；有界 signed 查询与真实碰撞见证一致 |
| M10 | PASS | 官方安装态 audit CLI：真实原始 CDR 健康例 + 16 个独立负例，覆盖缺 raw/样本、错误 SHA、错误插值、10.01 s、10.1°、负 raw 距离、伪成功、重复计箱、旧箱变更、错误选中位姿/抓取偏置等 |

逐测试名称、耗时与原始 XML 保存在 `wp_m2/final_controls02.xml`；分组索引在 `verification.json.controls`。M9 新跑的原始控制证据在 `wp_m2/safety_controls/g1r/`，不是重跑旧 G2-R 全链规划。历史接受 A1/A6/B1/B3/B6；拒绝 A2/A3/A4/A5/A7/A8/B2/B4/B5。

这些控制是有限夹具上的确定性 AND 门禁；92/92 不解释为产品成功概率或十箱可靠性。256/256 是**新算法已输出候选的准入一致性**，不证明候选集合相同。新支持谓词暂要求完整共面观测支撑，比旧部分支撑谓词保守，是否损失装载率须由未执行的 G2-M 评估。

## 认证余量与非计分演练

固定 P0A `validate_route_node` 实测 20 次，全部有效：

| 场景类 | 调用数 | 路线采样数 | 单次 RPC P95/最大 |
|---|---:|---:|---:|
| sparse（inputs03） | 10 | 8,417 | 1.750645 s |
| dense（历史 B6，已有五箱） | 10 | 17,407 | 3.433107 s |

取每类 nearest-rank P95 的最大值 ×1.2，认证预留 **4.119729 s**，另留响应 **0.050000 s**，总预留 **4.169729 s**。这是有限样本估计，不是最坏情况保证；两类轨迹长度也不同，不能把差异全归因于场景密度。密集夹具不是十箱终态。原始数据：`wp_m0/latency01/certification_latency/result.json`。

最终非计分 `final_readiness03` 使用显式 2 cm 名义载荷、固定安全模型、原生六段协议及实际保守包络；归档状态仅定义夹具起点，没有把旧获胜轨迹作为新规划答案。

| 指标 | 实测 |
|---|---:|
| 生成 + 认证 + 响应构造/逐箱持久化 | **1.068255 s** |
| 搬运箱体倾角保守上界 | **0.257994°** |
| 独立精确 FCL 24 对 raw signed minimum | **+0.064342326 m** |
| 在线 signed 距离下界 | +0.002000000001 m（不是精确全局最小值） |
| 六段采样数 | 20 / 28 / 34 / 23 / 24 / 28，共 157 |
| 认证期间搜索工作线程 | 0 |
| `/usr/bin/time` 最大 RSS | 166,000 KiB ≈ 162.11 MiB |
| 搜索线缆/采样存储预留峰值 | 120,016,582 bytes；返回后记账 0 |
| 响应摘要大小 | `final_timing_resource.json` 中记录（约 10 KiB） |
| 时间闭合 | ≤1e-6 s |

RSS 为包括已回收子进程的单进程最大值，不是同时刻所有进程 RSS 之和；搜索预留记账也不等同于 RSS。命令整体 3.01 s 包含静态启动、离线审计和退出，不能把它与单请求边界混为一谈。正式 audit CLI 再次通过，见 `wp_m2/final_audit03/result.json`。

原始请求/响应在每箱目录 Zstd 保存，压缩前后 SHA 和原始字节长度均记录；证书由捕获的原始请求+响应计算，不重新序列化后替换证书。最终发布完成时间包含 manifest JSON 构造与 fsync；完成时间的观测收据和离线审计另计。存储完整性、丢失与损坏负例已覆盖；未单独报告 Zstd 的 CPU 占比，不作压缩提速声明。

B0 诊断继承值：五个单场景中 **1/5** 的已归档采样倾角 ≤10°（A2）；其余为 78.915°、93.453°、163.877°、148.877°。该计数不是连续倾角证明，不改变冻结硬门，也没有重跑 B0 全链。

## 真实场景诊断、失败与未覆盖项

四次 `inputs03_seed0` 非计分开发诊断均未成功；完整输入、质量回执、拒绝绑定及最终路径/阶段计时保留在 `wp_m2/decision01..04/`。最后一次 **5.863872 s** 返回 `NO_CERTIFIED_PLAN_WITHIN_DEADLINE`，没有发送不完整认证或伪造 PLAN_READY。

观测事实：最后一次输入处理 1.160117 s，C++ 边界 4.673556 s；align 生成 0.209 s、采样校验 2.853 s（1,258 状态），pick_contact 生成 0.160 s、校验约 1.105 s（477 状态）后到达搜索停止点。认证余量保留，未延长十秒时限。

机制已经证实：当前完整采样复核消耗了大量原生调用前的时间；将距离查询限制到安全下界邻域没有测到明显改善。尚未把其中的机器人状态复制、FCL 工具/臂杆距离与世界碰撞开销进一步分离，因此不把某一个函数宣布为已证根因，也不外推可获得的提速。

14 个失败尝试的退出码/日志及输入均索引在 `failed_attempts.json`。主要开发修复包括 Jacobian 世界/组坐标不一致、phase 增量消息挂载/删除同名对象次序、贴壁无合法包络候选耗尽额度、旧 hull margin/top clearance 漏接，以及退出前路径证据缺失。另有构建接线、夹具设置和 CDR 填充比较控制错误，均保留原始失败。

尚未评估：五单场景计分、六对十箱影子对照、真实箱尺度下 ≤10 s 完整成功率、十箱完成率/装载率、小倾角搬运困难构型覆盖、生产接入。当前局部数值 IK 和有限候选不宣称完备；原始绕圈不改写。阶段性安全控制通过，不能据此接主链。

## 重放入口与交付

完整命令与执行起止/退出码在 `task_command_ledger.json`；新包 README 提供隔离环境及安装态入口。关键验收命令标签：`final_build02`、`implementation_freeze02`、`final_controls02`、`final_readiness03`、`final_audit03`。

本报告与小型 `docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt01/manifest.json` 在新工作树提交；完整原始证据仍在主仓证据根。跨代理研发记录只写主工作区 `docs/agents/eng/2026-12-11_2351_planning-cpp-mvp-m0-m2.md`，未使用邮箱或 agent_notify。
