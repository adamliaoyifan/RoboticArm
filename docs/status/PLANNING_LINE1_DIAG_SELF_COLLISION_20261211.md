# Line 1 只读诊断与 P0 末端自碰撞审计 — 2026-12-11

- status: diagnostics_complete; G-DIAG-0 literal gate blocked by unchanged pre-existing untracked source files; P0 safety rejected
- worktree: `/tmp/elfin-planning-demand-v2`
- branch: `perf/planning-demand-digests-20261210`
- base_revision: `8f681f59e40112b8a9a137420c933c0d5da9f8aa`
- native_source: pinned B0 `2a072a35`; original service executables unchanged
- plan: `docs/plans/PLANNING_LINE1_DIAGNOSTIC_AND_SELF_COLLISION_AUDIT_20261211.md`
- scope: strict read-only offline diagnostics; no product repair, no deployment, no motion authorization

## 1. 结论与门禁

**P0 自碰撞缺口已由行为实验证实。历史 14 条已采用轨迹中，9 条在修正 ACM 后被拒绝；本轮 A9、B7 两条新方案也全部被拒绝。必须先修复 SRDF 与场景加载后的 ACM，再评估轨迹形态或累计装箱能力。** 本轮只读，未实施该修复。

二层能力也已实测：A9 的局部探针 64/64 有效，B7 为 40/64；仅调整上层候选访问顺序后，两例均返回旧协议下的 `PLAN_READY`，独立支撑、重心与箱间零重叠检查通过。这支持调整层间调度可以在这两个冻结失败状态下找到方案；原生随机性仍在，各一次实验不能证明调度是唯一失败原因。**这些结果不证明两条轨迹现在能安全执行，更不证明已完成十箱放置**。

固定退让高度问题有独立证据：26 个历史 departure 失败请求，R1、R2 均为 26/26 局部分支恢复，且各 26/26 能用旧 B0 连接回原 `start_joints`。这些连接仍使用原 ACM，不能越过 P0 安全审计。

| 门禁 | 实测结果 | 判定 |
|---|---|---|
| G-DIAG-0：本任务源码、安装、历史证据不变 | 204,869 项 SHA/mtime 等信息前后无变化；本任务源码增量 0；残留原生进程 0 | 任务增量通过 |
| G-DIAG-0：字面要求 src 零未跟踪文件 | 主仓开始前已有 2 个未跟踪配置，结束时原样保留；worktree src 干净 | **blocked_preexisting_src_untracked**，不冒充全绿 |
| D0-C1 | 14/14 原 ACM 自碰撞分量重放通过；原六段证书原始字节 SHA 关联核验通过 | PASS |
| D0-C2 | 2/2 已知碰撞注入被修正 ACM 拒绝 | PASS |
| D2-C1 | 10/10 既有局部行为控制通过；新增 E1 二进制另跑 10/10 控制通过 | PASS |
| D1-b 原协议行为检查 | 2/2 原生完整六段认证、证书 SHA、支撑率≥60%、重心与零重叠通过 | PASS |
| D0 修正后安全结果 | 历史 9/14、新方案 2/2 自碰撞 | **REJECTED**，属于被诊断出的产品缺陷 |
| 样本完整性 | D0：14 条、8,652 J6 状态、10,000 随机状态；D1：64+64 探针、2 完整单位；D2：102+20+26×2；D3：64/64/128 次调用 | PASS |

G-DIAG-1 的控制与证据门禁通过，不意味着被审计轨迹安全。两个完整单位各只运行一次；A9 后处理失败只重跑后处理，没有重跑原生计分单位。

门禁与完整性：[verification.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/verification.json)；[install_integrity_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/install_integrity_audit.json)；[process_cleanup_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/process_cleanup_audit.json)。

## 2. 冻结边界与证据来源

执行版本以用户本轮明确指定的 `8f681f59...` 为准，没有回退到计划页头列出的旧 `44493b1e...`。原生三服务使用与 `install-plan-opt-base` SHA 完全一致的 B0 文件副本；新增审计程序仅构建在本证据目录的 `diagnostic_build/`。两棵 `src/`、主安装、两个隔离安装、历史两轮实验与分析归档均未修改。

解释器为 ROS `/usr/bin/python3`，通过 worktree 的 `scripts/setup/env.sh` 加载环境；CPU 10/11、`ROS_DOMAIN_ID=224`、`PYTHONNOUSERSITE=1`、`PYTHONDONTWRITEBYTECODE=1`。只读加载主安装和隔离 overlay，不启用 Atlas，不启动 Gazebo/实机。全部场景继续使用归档 inputs03 的 2.01 m 几何与原变换。

A9 为随机连续尺寸实验第九箱的冻结失败状态；B7 为四挡箱型实验第七箱的冻结失败状态。状态中的此前箱体仅作为冻结几何，并不因此被重新宣称为已安全执行。

未改动的两项主仓既存未跟踪文件：

- `src/luggage_description/config/scene_tf_site_20261020.yaml`
- `src/luggage_perception/config/livox_d555_jerk678_20261209.yaml`

归档 synthetic context 的 domain/policy/samples 三个摘要均恢复并验证。针对 D3 与退回连接，进一步从原始质量见证和原始箱位恢复 A9/B7 各 64 个绑定；A9 的 9 个 compact 箱位使用原 `candidate_region` 位姿恢复符号位，并用原候选哈希校验。恢复的全部 PLACE 请求字段（包括 snapshot_id）与历史请求精确相等。恢复输入不授予执行权限。

二进制、来源与构建日志：[diagnostic_binaries_manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/diagnostic_binaries_manifest.json)。精确绑定：[A9 64 个](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d3_client_profile/archive_complete_a9/index.json)、[B7 64 个](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d3_client_profile/archive_bound_b7/index.json)。

## 3. WP-D0：末端自碰撞

### 3.1 SRDF、加载后的 ACM 与行为控制

源 S20/S30 均存在 4 个可动末端链接 × link1..5 的 20 项 `Never` 豁免。审计分别移除 SRDF 与加载后场景 ACM 中的指定豁免：A1=link1..4，A2=link1..5；EEF↔base 原已禁止，保持禁止。吸盘与负载、底座与立柱、相邻本体和固定末端内部等其他豁免保持原样。

14 条已采用轨迹实际归档了 42 份三阶段场景；失败 A9/B7 未生成全链证书，因此不存在可伪称为历史证书输入的三阶段 CDR。对它们先审计归档 PICK/PLACE 局部请求携带的 4 份原始场景，再对精确恢复绑定产生的 pick/carry/retreat 六份场景做补充 ACM 审计，明确标记为重建数据。

D0-C1 重放的是原认证采样数组的 **self-collision 分量**，仍使用 1 mm 数值接触策略；原始全世界碰撞认证通过原证书字节核验关联，而非把 self-only 重放冒充一次新的全世界认证。D0-C2 在同一场景加载/修正通路注入两个关节状态：camera_link↔link3 原始接触深度 19.160 mm，suction_panel↔link3 为 20.874 mm，均被拒绝。控制通过后才解释 A1/A2 审计结果。

矩阵及控制：[d0_self_collision/srdf_acm_matrix.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/srdf_acm_matrix.json)；[d0_self_collision/failed_state_phase_acm_reconstruction.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/failed_state_phase_acm_reconstruction.json)；[d0_self_collision/controls_c1_c2.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/controls_c1_c2.json)。

### 3.2 CAD/FCL 扫描

J6 每个姿态 721 点，9 个指定 J5 姿态与 home/up/observe 共 12 组，总计 8,652 点；24 点因精确 ±2π 略超 URDF 的 ±6.28 界而标为越界，没有夹紧或隐去。随机扫描使用 PCG64、seed=20261211，共 10,000 个关节限位内状态，越界 0。

下表每格为 **raw 零容差碰撞状态数 / 超过 1 mm 策略阈值的状态数**，分母均 10,000：

| EEF | link1 | link2 | link3 | link4 | link5 |
|---|---:|---:|---:|---:|---:|
| suction_panel | 134/134 | 263/262 | 1082/1074 | 0/0 | 0/0 |
| eef_mount_adapter | 66/66 | 148/145 | 1359/1344 | 0/0 | 0/0 |
| camera_link | 70/68 | 137/136 | 1078/1057 | 0/0 | 0/0 |
| mid360_mount_frame | 52/52 | 118/116 | 875/852 | 0/0 | 0/0 |

link1..3 的 12 对在折叠姿态下实际可碰撞，不能再称 `Never`。link4/link5 的 8 对在本次 10K 与 J6 扫描中未发现碰撞；没有任何一对符合 >99% 的 `ALWAYS_COLLIDING`。这只是采样结果，**0/10K 不构成全关节空间不碰撞证明**。四种 EEF 对 link5 的随机样本最小 FCL 有符号距离分别约 64.342、86.772、145.748、120.844 mm（按上表 EEF 顺序）。本轮 CAD 数值扫描采用实际归档 S20 模型；S30 已做 SRDF/命名拓扑审计，不冒充独立 S30 几何扫描。

完整 24 对距离/深度、最差关节与接触点：[d0_self_collision/j6_sweep.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/j6_sweep.json)、[d0_self_collision/random_10k_sweep.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/random_10k_sweep.json)。

### 3.3 历史 14 条采用轨迹

A1 与 A2 的结论、策略碰撞样本数一致。以下采样为实际证书中的 ≤10 ms 数组；碰撞时间占比按相邻时间间隔加权，分母为六段名义总时间。深度是 FCL 返回的 raw 接触深度，不等同于物体应平移的最短脱离距离。

| 箱号 | A1/A2 | 超阈值采样点 | 碰撞时间占比 | 最大 raw 深度 mm |
|---|---|---:|---:|---:|
| A1 | PASS | 0 | 0.00% | 0.000 |
| A2 | REJECT | 408 | 1.70% | 174.145 |
| A3 | REJECT | 2898 | 17.64% | 83.870 |
| A4 | REJECT | 2691 | 9.30% | 247.948 |
| A5 | REJECT | 1901 | 31.11% | 141.617 |
| A6 | PASS | 0 | 0.00% | 0.000 |
| A7 | REJECT | 2736 | 8.97% | 170.034 |
| A8 | REJECT | 2230 | 21.72% | 84.468 |
| B1 | PASS | 0 | 0.00% | 0.000 |
| B2 | REJECT | 2119 | 7.36% | 297.446 |
| B3 | PASS | 0 | 0.00% | 0.000 |
| B4 | REJECT | 5235 | 17.99% | 168.855 |
| B5 | REJECT | 3167 | 16.24% | 317.071 |
| B6 | PASS | 0 | 0.00% | 0.000 |

主要碰撞发生在空载 align 与携箱 carry，涉及末端对 link3，B2 carry 另涉及 link2。未把其他无碰撞段省略；每箱每段每对的完整统计、最差 q、世界接触点和逐个碰撞采样都已保存。
[d0_self_collision/trajectories_14_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/trajectories_14_audit.json)；[碰撞采样索引](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d0_self_collision/colliding_samples/index.json)。

## 4. WP-D1：二层可放性与完整链路

### 4.1 分层局部探针

使用原观测吸盘足迹、原几何 admission 与 bound screen；仅为采样直接访问上层生产流，不消耗原生全链额度。每例 64 个唯一 position/contact，覆盖规定的全部支撑高度。原 B0 局部预算 2 s、seed 0..7、单次 IK 50 ms；仍按原有分支上限返回，未放松安全或支持率。

| 状态 | 支撑高度（floor-relative m） | 探针数 | PLACE_VALID | 失败阶段 |
|---|---:|---:|---:|---|
| A9 | 0.236 | 22 | 22 | 无最终失败 |
| A9 | 0.266 | 6 | 6 | 无最终失败 |
| A9 | 0.302 | 36 | 36 | 无最终失败 |
| B7 | 0.240 | 16 | 16 | 无最终失败 |
| B7 | 0.250 | 4 | 4 | 无最终失败 |
| B7 | 0.270 | 24 | 0 | departure 24；entry-only 0 |
| B7 | 0.300 | 20 | 20 | 无最终失败 |

有效探针搜索中仍出现碰撞或关节跳变拒绝；这些是原检查器拒绝某些种子的正常行为，不应从“最终存在有效分支”推导为所有种子均无碰撞。完整 `(height, depth_band)` 的计数、拒绝次数、通过/失败 TCP 世界坐标范围在探针 JSON 中。

B7 的 0.27 m 组在本次 depth≥19 的 24 个绑定上全部 departure 失败，不代表整个高度不可放：完整流后来找到不同位置/抓取绑定上的有效候选。

[d1_layer2/a9_probes.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d1_layer2/a9_probes.json)；[d1_layer2/b7_probes.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d1_layer2/b7_probes.json)。

### 4.2 各一次完整反事实

只在内存包装器中按较低支撑高度先访问上层生产者，并按同样方向调整批次派发；保留原 8 维布局分、严格支配比较、全部 fallback 和候选覆盖。原 1200 s、32/64/32 额度、2 GiB 会话 cap、seed0、A0、Wave A 开关与 B0 原生参数保持。包装器的排序/覆盖控制与 readiness 演练通过。

| 指标 | A9 | B7 |
|---|---:|---:|
| 最终状态 | PLAN_READY | PLAN_READY |
| 首条证书 s | 20.460 | 22.274 |
| 准备回调墙钟 s | 212.794 | 262.973 |
| slots/native/branches | 28/64/1 | 28/64/8 |
| 支撑高度（floor-relative m） | 0.236 | 0.270 |
| 独立支撑面积比例 | 62.500% | 89.683% |
| 重心在支撑凸包 / 箱间重叠 | 是 / 0 | 是 / 0 |
| 名义六段总时长 s | 256.742 | 345.304 |
| carry 名义时长 s | 201.941 | 263.163 |
| 携箱最大倾角 deg | 169.644 | 165.568 |
| 原认证 / 修正 A1 / 修正 A2 | PASS / REJECT / REJECT | PASS / REJECT / REJECT |
| 墙钟分解闭合误差 s | 0.0 | 0.0 |

A9 在原布局分上证出低层候选后，继续尝试布局分更好的高层区域，最终用满 native=64；B7 也用满 native=64。顺序变化没有把原 8 维目标替换成“高度最优”。访问过的精确 native_regions 和原账本均保存在 audit.json。

新 A9 的碰撞位于 align/carry；新 B7 位于 align/pick_lift/carry。两者即使具备原完整认证与合法静态支撑，也仍不具备修正后安全性。倾角来自认证采样点的 FK×原附件变换，未卷绕关节、未重定时。

支撑复核独立于生产 admission：对已断言水平且为四分之一转朝向的名义矩形做面积并集和支撑凸包检查，支撑层高度匹配数值阈值 1e-8 m；箱间体积交叠记录原始值，并以 1e-12 m³ 排除浮点噪声。它仅检验理想静态几何，不检验真实承载变形。

新方案原始证书、三场景、完整 trace、支持复核、A1/A2 逐样本审计：[A9](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d1_layer2/a9_fullchain/audit.json)、[B7](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d1_layer2/b7_fullchain/audit.json)。耗时分解：[A9 breakdown](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d1_layer2/a9_fullchain/breakdown.json)、[B7 breakdown](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d1_layer2/b7_fullchain/breakdown.json)。

## 5. WP-D2：入口与退让分解

| 探测 | 样本与控制变量 | 结果 | 可支持的结论 |
|---|---|---|---|
| E1 | 102 条原 entry 失败；每条 64 个显式 Halton 初值 × 200 ms；IK 关闭碰撞检查 | 6,528 次均未找到运动学解 | 本有限 KDL 探测未找到解，不能称解析不可达；因无解，后续原/A1/A2 碰撞分类为 not_evaluated |
| E2 | 20 条跨入口 TCP 世界 X 分位样本；箱体位姿固定；接触中心移至观测完整足迹允许的最小 container-X 位置 | 0/20 完整 PLACE；其中 2 条推进至 departure 后失败 | 单独改偏移不足；部分入口可以被偏移救活，组合低退让高度尚未试验 |
| R1 | 26 条原 departure 失败；只改 exit_world=entry_world | 26/26 有效 PLACE，26/26 退回连接成功 | 固定 +0.25 m 退让并非这组样本的必要条件 |
| R2 | 同 26 条；只改 exit_world=release_tool+0.10 m | 26/26 有效 PLACE，26/26 退回连接成功 | 同上；不构成可不经认证的默认高度变更 |

E1 的初值序列确定，不表示 KDL 内部随机重启确定，也不表示多分支穷尽。E2 20 条中只有 11 条有超过数值噪声的实际位移，其余已在该方向的合法极限；最大旧点→新点位移 343.594 mm，不能误读为“相对箱中心偏移 34 cm”。第三条 E2 样本虽触发碰撞回调，但入口最终仍失败，没有计入两个真正通过入口的样本。

R1 相对 release tool 上提 0.15 m（相对 settled 箱顶约 0.20 m），R2 分别为 0.10/0.15 m；原主路径为 0.25/0.30 m。R1/R2 逐字段确认只有 exit_world 改变，原 request_id/snapshot_id 留作派生来源标识，另以新的实际 CDR SHA 绑定变体。每个恢复请求只取第一个有效局部分支，做一次原 B0 的退回连接到原 start_joints；未在多条分支中择优重抽。

退回场景由精确恢复的原绑定经未改动构建器产生，明确标为派生三阶段场景。52 条退回连接保留原请求、原响应和端点/场景 SHA 关联；它们是无时序几何连接，没有生成新的完整操作证书，且仍受原 ACM 缺口影响。

[d2_place_ik/controls_10.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d2_place_ik/controls_10.json)；[d2_place_ik/e1_controls_10.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d2_place_ik/e1_controls_10.json)；[d2_place_ik/e1_102_unconstrained_ik.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d2_place_ik/e1_102_unconstrained_ik.json)；[d2_place_ik/e2_20_door_offset.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d2_place_ik/e2_20_door_offset.json)；[d2_place_ik/r1_r2_26_departure_retreat.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d2_place_ik/r1_r2_26_departure_retreat.json)。

## 6. WP-D3：固定输入的客户端函数归因

最终剖析对精确恢复的 A9 64 个历史绑定执行 64 次 materialize、64 次 intern 和 128 次 work_keys；计时段内没有原生 RPC 等待。只为剖析建立新的存活会话期限，不改变任何完整规划实验的 1200 s 预算。剖析会话仅持有对应客户端数据，不复制整个历史搜索的生产者与原生结果账本。

**以下全部为插桩归因，不是未插桩耗时基线或提速预测。** cProfile 使用调用墙钟计时；该剖析期间另有独立诊断进程，存在调度等待。表中另列本进程 CPU 时间；类型包装器自身约 10.808 s 的 self time 也可在 top50 看到，不能忽略或外推成生产损耗。

| 阶段 | 次数 | 插桩墙钟 s | 本进程插桩 CPU s |
|---|---:|---:|---:|
| candidate_scenes | 64 | 40.104 | 30.732 |
| candidate_intern | 64 | 7.772 | 5.782 |
| work_key_compute | 128 | 55.744 | 42.321 |

**该工作负载没有支持“octomap/ACM 编码占主要成本”的猜测。** A9 pick 场景有 758 个 world CollisionObject（746 个占据体素 box、8 个旧箱、pickup_box 和环境对象），octomap.data 长度为 0，ACM 只有 17×17。

- `_encode` 按类型累计：octomap 0.065 s、ACM 0.277 s、CollisionObject 4.986 s。完整类型分解包含各自 `_message` 与 `exact_value`，保存在 summary。
- `_field_tree`：约 6,392.8 万次调用，self 31.002 s / cumulative 50.122 s；`_message`：约 2,834.6 万次，self 14.718 s / cumulative 28.541 s。消息重建、字段树遍历仍反复覆盖大量不变对象。
- pickle.loads self 5.724 s，pickle.dumps self 5.527 s；原生 ROS serialize 调用累计 5.258 s。完整 zlib / pickle / serialize / deserialize 明细见 summary，不遗漏零或很小的项。
- build_operation_scenes 三阶段循环体：pick 9.839 s、carry 9.092 s、retreat 9.535 s；共享的初始解码、ACM 重置等只计入总阶段，没有任意摊给某一相位。

这些 inclusive/cumulative 数值有嵌套，不能相加成独立耗时。后续 Scene/Key 优化应优先研究不变对象/完整冻结消息的复用边界和三阶段 eager 构建成本，而非仅围绕本工作负载为空的 octomap 做缓存；收益必须另做无插桩单因素验证。

[d3_client_profile/a9_profile_summary.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d3_client_profile/a9_profile_summary.json)；[d3_client_profile/a9_top50.txt](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d3_client_profile/a9_top50.txt)；[d3_client_profile/scene_inventory.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/d3_client_profile/scene_inventory.json)。

## 7. 失败尝试、完整性与适用范围

所有未合格演练均保留：真实相机 context 重建摘要不符；两次过量采样器中断；一次 domain 占用；重拟合接触导致历史请求不匹配；原始流恢复仅命中 5 条后达到 admission replay 上限；55 条普通箱位后缺少 compact 箱位；未齐 64 条时的 profile 前置断言；A9 后处理缺少 Shapely。后续分别采用归档数组恢复、有界分层采集、串行服务、原见证精确绑定、compact 原位姿哈希校验及独立矩形支撑计算解决。没有用新成功覆盖旧失败。

102 个 E1 无解、20 个 E2 无完整分支、B7 24 个局部失败等属于有完整原始边界数据的**被测结果**，不是被删掉的运行异常。验证程序另核验了 646 份局部/IK/连接请求响应 CDR 原始 SHA；完整证书与绑定恢复有各自的独立 SHA/字段核验。

先冻结 P0 SRDF/加载 ACM 修复，再在修正安全模型下复验层间调度、低退让 fallback 和轨迹质量。此轮不下发产品修改，不启用默认，不发执行授权。

明确 not_evaluated：实机与 Gazebo 执行、倾斜负载吸持能力、支撑变形、完整解析 IK 不可行证明、未插桩 Line 3 提速、未知箱序列的十箱完成率。N=2 完整实验是两个特定冻结失败状态的能力诊断，不是统计可靠性验收；原生随机重启也没有被修复。

失败索引：[failed_attempts.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/failed_attempts.json)。全部可回溯工件：[manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211/manifest.json)。
