# 随机 10 箱离线连续规划实测（2026-12-11）

结论：**完成 8/10 箱认证与假设落位，10 箱目标未达成。第 9 箱 SEARCH_INCOMPLETE / NATIVE_CAP，第 10 箱未启动。** 这是固定随机序列在现有搜索与配额下的结果，不是舱内最多只能装 8 箱的容量证明。

## 范围与冻结条件

用户选择离线连续规划，每箱完整认证后更新累计场景；随机生成不同尺寸并打乱顺序，不设耗时验收门。尺寸随机种子 20261211，毫米整数均匀采样 W[400,600]、D[300,450]、H[200,350] 后打乱，workload.json 固定全部输入。仅测试这一种顺序，没有换尺寸、换种子或跳过失败箱。

执行代码为 perf/planning-demand-digests-20261210 的 628511e6b7577469d6947f40daadab17c135187f，启动时 dirty=0。保留 Track 1 与 Wave A opt-in 客户端，**未实施 Wave B / Wave A2**。三份原生二进制 SHA 与 install-plan-opt-base B0 一致。ROS Humble / /usr/bin/python3，CPU 10/11，domain224，EIT* seed0，reference/demand/identity-reuse/contact-quality-reuse/priority/V2/ordered，direct-check off，prune-certified-layout-ties on。

沿用历史 inputs03 的 floor_z_container=0.53、ceiling_z_container=2.01，不混用部署 2.117m 场景。保留每箱 1200s、32/64/32 配额、2GiB 搜索会话限额、10ms 完整六段原生认证。无 Atlas、无 Gazebo、无实际运动、未写主 install、未改生产默认或原生程序。

箱顶质量样本与落定状态是显式理想合成夹具，不冒充观测。保守箱体包络按认证结果的预期 settled 位姿加入碰撞场景；原始未知体素不转自由。下一箱 start_joints 精确等于前一箱认证 retreat 终点；每次原始认证场景包含此前全部箱体。

## 逐箱结果

| 序号 | 箱体 ID | W×D×H（mm） | 结果 | 准备时间（s） | 名义六段时长（s） |
|---|---|---|---|---:|---:|
| 1 | synthetic-box-01 | 523×337×226 | 认证采用；底层 | 229.65 | 47.74 |
| 2 | synthetic-box-08 | 567×319×277 | 认证采用；底层 | 192.26 | 239.76 |
| 3 | synthetic-box-04 | 564×354×310 | 认证采用；底层 | 355.48 | 164.23 |
| 4 | synthetic-box-07 | 526×391×236 | 认证采用；底层 | 261.74 | 289.24 |
| 5 | synthetic-box-10 | 412×389×266 | 认证采用；底层 | 343.29 | 61.08 |
| 6 | synthetic-box-06 | 455×386×236 | 认证采用；底层 | 283.11 | 129.19 |
| 7 | synthetic-box-02 | 474×374×302 | 认证采用；底层 | 98.07 | 304.75 |
| 8 | synthetic-box-09 | 467×390×274 | 认证采用；上层 | 207.20 | 102.63 |
| 9 | synthetic-box-03 | 560×405×232 | 未证出；NATIVE_CAP | 112.74 | — |
| 10 | synthetic-box-05 | 554×352×323 | 未启动 | — | — |

名义时长只累加六段时间参数化轨迹，不含感知、吸附/释放等待等，不能解释成实际执行时间。第 7 箱名义时长约 304.75s，长路径问题仍存在；本次未进行性能验收。准备进程最高观测 RSS 为 3741.9MiB（第 3 箱）；2GiB 是搜索会话记账限额，不是响应 trace 构建的进程 RSS 上限。本结果不构成 Wave A2 内存门禁通过。

前七箱在底层。第八箱底面绝对高度 0.840m，顶部 1.114m，独立精确名义多边形支撑率 0.646153846，重心位于支撑凸包内；与完整原生认证一起通过。布局见 layout.png / adopted_layout.json。

## 第九箱的直接证据与判断边界

- 三个服务全程存活，捕获完整，退出码均为 0；不是第七箱早先发生的服务失联。
- 28 次 PICK 响应均得到 2 个有效分支并返回 BRANCH_LIMIT。64 次 PLACE 响应全部 NO_LOCAL_BRANCH；全部 complete=true，各处理完 8 个指定 seed，共 512 个 seed 索引。这是有限种子域完成，不是完备 IK 无解证明。
- 无 aperture IK、connection 或 certification 调用；此次失败停在 PLACE 局部见证阶段。
- 消耗 slots/native/branches=28/64/0。64 次原生候选都在 floor-relative support_h=0.584 的区域（绝对支撑高度 1.114m，即第八箱箱顶），depth=15..22。
- 调度记录保留了 support_h=0.236、0.266、0.302 的较低支撑区域，但未给这些区域原生尝试。由此可确认有限配额集中在更高支撑层；**不能断言较低层一定能成功，也不能断言该箱物理上无解**。
- B0 本接口诊断只有种子/分支/步长汇总，没有逐失败点 IK、碰撞对或关节跳变计数。仅凭 NO_LOCAL_BRANCH 无法进一步区分 IK 不收敛、碰撞与局部连续性失败。完整原始请求/响应及场景已保留，可供后续 Wave B 原生诊断使用；本轮没有为得到成功而重试、增配额或改策略。

## 失败保留与两次明确的续跑

1. attempt01/box07：此前已采用 6 箱。三个原生进程几乎同时收到 SIGINT/SIGTERM，发送方未知；首个 PICK 已返回两分支，之后出现 107 个 BACKEND_UNAVAILABLE。该次不作容量证据。保留全部数据后，gen2 只使用同 SHA 的独立 native_runtime 路径与独立进程组，增加运行期健康门禁，readiness03 通过，从完全相同 state07 续跑成功。不同路径规避广泛进程匹配只是防护，不能据此认定信号发送方。
2. attempt02/box08：服务正常但 0 候选，2.04s 结束。原合成夹具将新箱顶部分 XY 网格一律置未知，造成 15,308 次 unknown_above_floor 拒绝。只读对照修正这一额外限制后得到 1,606 个候选，精确名义多边形支撑复核 0 失败、最低 0.619077。gen3 仅让完整箱顶网格供应新支撑，部分网格保留原层，精确 cargo 碰撞与原未知体素保留。10 组既有行为控制、4 组独立支撑控制、readiness04 通过后从相同 state08 续跑；每个采用结果额外通过精确支撑面积与重心检查。旧夹具、失败和反事实均保留。
3. attempt03/box09：最终有效的有限配额规划失败；停止，不跳到第十箱。

因此这是一条有明确基础设施/夹具修订记录的累计离线序列，不是原样一次启动连续 10/10 可靠性试验，也不是实机堆叠验证。

## 验证与回溯入口

final_audit.json 对采用的 8 箱全部通过：工作负载顺序与状态 SHA；父证书与关节连续性；原始 request+response 的 certificate_id；每箱六段有效且采样 <=10ms；认证场景包含全部此前 cargo；输入压缩/原始哈希；map_revision 连续；B0 原生 SHA；运行期存活/退出；精确支撑。566 个已归档安装态 Python 文件在末次核对均未变化。

- manifest.json：全尝试索引、命令、状态哈希、最终 NOT_MET。
- state01..09.json、workload.json：随机输入与累计状态；第十箱只有预先冻结的 workload 项，无伪造状态或认证。
- attempt01 / attempt02 / attempt03：所有成功、失败、边界原始 CDR、trace、内存和日志。
- box07_failure_audit.json、box08_geometric_attribution.json、box08_boundary_shadow.json、box08_shadow_exact_support.json、box09_local_failure_audit.json：分阶段证据。
- runner_gen1 / runner_gen2 / tools：每代实验夹具/运行器及 SHA；未修改生产源代码。
- installed_python_sources.tar.gz、native_artifacts、model_config_dependencies：566 个 Python 文件、三份 B0 原生程序、22 个被引用模型配置文件；系统 ROS/MoveIt/KDL 库仍是环境依赖。
- source_inputs03：原始冻结输入副本；baseline_launch.json 保留原路径映射。
- retention_receipt.json：主工作区持久证据副本与逐文件 SHA 校验。硬链接副本防止仅删除 /tmp 名称导致丢失，**不是独立介质备份**。

所有数据位于主工作区 docs/status/evidence/planning_offline_ten_boxes/20261211/；同名隔离工作树证据保留。单箱回放命令见各 attempt 的 manifest：按 OFFLINE_PACKING_STATE 选择该 state 文件，使用对应代 replay 脚本，并选择全新 evidence 目录。历史路径写在冻结脚本/配置中，异地恢复需按清单恢复或显式重映射路径；原生 KDL 随机性意味着可回放输入不等于保证重新得到同一轨迹。
