# 空 ULD 进场验证计划 v1

状态：计划已定义；未派发、未运行。`dispatch_ready=false`：执行前须将本文命令模板中的运行资产路径、哈希、输出目录和独立放行绑定为新合同。不得沿用旧 live 放行或覆盖已有 manifest。
受测产品：`27f53afd8b0d52cb816ca23f9f8a2b38dc7e1dc4`；工程证据提交 `98409ab3`。独立工作树 `/home/adamliao/.cache/elfin-entry-survey-20261125`。已有 15 包构建、300 安装检查、351 项安装态测试通过；这不替代 live 结果。

## 目标和范围

验证每个空 ULD 进场一次 survey，能否在既定视角与预算内取得整个 active interior 的可信空间证据，然后返回抓取区。known occupied 合法计入“已知”，绝不能把“全覆盖”解释成“全空”。本轮不生成箱、不调用 Prepare/执行装箱、不探索容量。

环境固定为 Gazebo Fortress、现有完整机器人/相机/吸盘/ULD 模型、joint_operation profile、observer owner、RGB-D+LiDAR、0.02 m 分辨率、ROS_DOMAIN_ID=7、无 GUI/RViz。所有具体模型、场景摆放、标定、工具、传感器配置和结构先验身份来自冻结资产，不复制历史数值代替当前配置。

## 案例和顺序

1. E0 冻结：核对 clean product checkout、build receipt、安装字节、四视角池、survey JSON、profile、依赖/权重链接的最终目标及哈希。恢复配置须显式 max_container_view_jobs=0；不传入单独初始 view-poses。提供配置才称 runnable。独立复核运行资产及放行；记录原有离线控制，不盲目重跑全库。
2. E1 非运动预演：独占仿真槽位，使用官方 rehearsal，wall=900 s、cleanup=90 s。只允许协调器已有重试规则，不能人为添加失败类型重试；记录每次启动和失败，未 ready 则不启动 survey。启动失败不消耗产品箱样本。
3. E2 主案例 A：新鲜空 ULD、新 owner epoch；observed-only，RGB-D+LiDAR。survey-only 恰一次，不用失败后重跑挑最好结果。最多四个不同 aperture intents，每个最多一次运动，最后一次返回。不人为清除占据、不增加视角、不改变 unknown/余量/支撑语义。
4. E3 离线审计：按每次实际 capture 的完整 lease/pages 重算以下指标，核对 runner verdict；绘制逐视角覆盖及末帧 unknown 三维分布。通过/失败均保留输入及报告。
5. 条件案例 B（本合同不发射）：若未来提供独立、有效、可部署的 P2 空场核验记录，另行冻结 verified-empty 案例。无记录即 not_evaluated，不用仿真真值、案例 A 自身输出或人工 JSON 假造独立核验来源。它不能覆盖案例 A 判定。

总量：本代仅一次不计产品分的进场 survey；零 carry 求解实验、零产品箱。一次通过只证明该次机制可用，不估计可靠性、不推导成功率。本计划没有多次 AND 成功率门；可靠性目标和重复样本数必须在后续独立计划定义。

## 必测指标与判定

| 指标 | 定义/证据 | 本轮要求 |
|---|---|---|
| 身份一致性 | 产品/install/config SHA；epoch、scene、geometry/config digest、validity generation | 前后零受保护字节漂移；survey 全程身份不切换；修订号/采集时间不倒退 |
| 全域完整性 | full ReadCells 页游标、尺寸、active mask；N=active 格总数 | 页连续、无重复缺页；N>0 且保持不变；不得缩 ROI 或改变分母 |
| 可信覆盖 | C=合规 sensor free+sensor occupied+有效 structure occupied+有效 P2 free，按单格当前状态互斥统计；U=N-C | 最终 U=0，C/N=100%；独立重算与 driver 完全相等；legacy declared-free 不计入 C |
| 证据来源 | 各 source/state 数量、P2/P3 authority、实际传感器 receipts、TF/掩膜链 | 非法组合/失效授权为零；案例 A 无 P2 free；各来源单独报告，不能把 prior 记为 LiDAR 收益 |
| 实际观测收益 | 每视角 U_before、U_after、新确认格集合差、退回 unknown 集合差；free/occupied 分别统计 | 每次实际 capture 必须可核对；无最低单视角收益要求，0 收益如实记；预测收益不得替代实测 |
| 视角/动作次数 | intent ID、IK/action UUID、起终关节、阶段 trace | ≤4 个不同视角；每 intent ≤1 次运动尝试；正常收尾返回恰一次；不进行 carry 后自动补观测 |
| 动作安全/故障处理 | native IK、全臂守卫 MoveGroup 请求响应；实际 joints | 到达/返回须成功；仅具名运动前 IK 拒绝可换下一 intent；未知执行状态立即停止，不隐藏重试；沿用已有守卫和控制容差 |
| 实验时间预算 | 主机 monotonic：初始化、快照、选点、IK、规划、运动、驻留、返回、最终快照；sim time/RTF 另列 | survey 总计≤600 s；新视角最迟480 s截止，120 s保留给返回和最终采集；每视角≤120 s及原有更短调用限额；这是实验封顶，不是生产节拍承诺 |
| 观测等待/采集性能 | wall/sim stamps、实际帧率、drop/eviction、每阶段耗时、峰值 RSS/磁盘 | 全部记录；不预设“快多少”；重叠区间取并集，总时长与阶段账核对，未归属时间单列 |
| 采集完整性 | 每个实际执行边界（最多4视角+1返回）的 snapshot、owner 页、原始 CDR、LiDAR 审计 | required missing=[]，capture_complete=true；缺证据不得判 PASS；未执行视角不伪造样本 |
| 故障窗口 | 失败触发前10 s/后5 s实际传感器时间跨度和消息数；主机驻留另记 | 逐必要主题验证实际内容；不能用“等待25 wall秒”代替跨度。启动太早使前窗不可能时明示截断/不适用，不能填 PASS |
| 流程隔离 | driver trace、spawn/Prepare/execute 调用账、恢复计数 | spawn=0、Prepare=0、产品 execute=0；完成标签 ENTRY_SURVEY_COMPLETE；产品始终 not_evaluated |
| 资源与清场 | 内存/录制缓存、输出大小、归属 PID/PGID、stop_sim 结果 | snapshot缓存2 GiB；单次输出≤64 GiB、全任务≤128 GiB，开始至少20 GiB保留空间并满足预计输出空间；预算触顶先保全失败输入再停止；归属栈残留0 |

必须同时报告 sensor-free 比例、sensor-occupied 比例和 unknown 比例；覆盖100%并不要求 free100%。若 occupancy 很高，不能为了过门清掉真实障碍。二维自由列数仅作辅助图，不能替代三维全域分母。

运动安全结论限定为本次守卫与执行证据，不宣称实物无碰撞保证。没有实际出现的 IK 拒绝、身份变化等 live 分支记 not_evaluated，可另引用已有离线控制，不能冒充本次覆盖。

## 冻结命令模板

工程将 `WS/E/DEPS/PROFILE/RECOVERY/BUILD` 解析为唯一绝对路径并绑定哈希；`E` 必须为全新目录。下列为派发前模板，当前不应直接执行。

```bash
cd "$WS"
scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output "$E/install.json"
scripts/production/run.sh /usr/bin/python3 scripts/production/rehearsal.py --evidence "$E/rehearsal" --semantic-deps "$DEPS" --build-receipt "$BUILD" --profile-config "$PROFILE" --wall-time-s 900 --cleanup-time-s 90 --domain 7 --occupancy-backend observer --observation-sources rgbd_lidar
# 上条 STARTUP_READY 且清场后才执行：
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence "$E/survey01" --semantic-deps "$DEPS" --build-receipt "$BUILD" --profile-config "$PROFILE" --pickup-recovery-config "$RECOVERY" --domain 7 --occupancy-backend observer --observation-sources rgbd_lidar --map-initialization observed-only --entry-survey-config "$WS/scripts/production/config/entry_survey_v1.json" --start --entry-survey-only --driver-timeout-s 1200 --failure-hold-s 25
```

1200 s 是包含启动/驱动的外层看门狗；不能延长内部600 s。派发时还须绑定该版本 runner 实际执行的 observation/failure-window/lidar 审计 argv（entry-survey consumer），不是临时换用 Prepare 判官。执行者只读产品、配置、阈值、冻结清单和判官；修复必须新代冻结。槽位等待单独记录，不计 survey 耗时。

## 失败数据与复放

| 边界 | T1 | 失败时 T2 | 窗/格式/限额 | 检查方式 |
|---|---|---|---|---|
| 初始化/地图 | epoch、完整计数、source、stage耗时 | 配置、快照描述、全部 ReadCells 请求响应及当前 unknown 键 | 每capture CDR+JSON；计入64 GiB | 同版 entry_coverage 重算与记录逐字段对照 |
| 视角与返回 | intent、预测/实测增益、动作状态/关节/时限 | 对应真实scene、TF/内参、起终点、IK及MoveGroup原始请求响应 | 最多5运动边界；失败10s/5s窗口 | 按本请求scene/attachment绑定解码，禁止复用另一请求scene |
| 传感器 | raw→mask→receipt→map关联和drop/eviction | raw深度/LiDAR、掩膜、TF、receipts和bag | 现有2 GiB ring及逐边界snapshot；总额64 GiB | entry-survey LiDAR CLI和capture判官；身份/时间关联 |
| 终态 | result、最后地图、总账、teardown | 原因码及首失败边界上下游输入 | JSON/CDR/日志/SHA清单 | 独立重算coverage、查零产品调用、核残留 |

保留所有启动尝试和错误，日志不覆盖；压缩、清单、关闭文件完成后才清场。采集开销未建立独立无采集对照，计入本次实测总时长，不宣称无开销。未来复放脚本须先用已知合法/具名拒绝控制资格化并保存源码，再读案例；不得一次性执行不落盘脚本后只保留结果。

## 结果列与下一步

分列输出 `task_execution / entry_coverage / guarded_motion / capture / product`。
当最终覆盖、身份、返回、采集、隔离全部通过时才可记进场 PASS；coverage不足即该目标 FAIL（或明确 incomplete），缺关键记录则对应 not_evaluated/incomplete，不能把正确拒绝说成覆盖成功。出错仍可 task_execution=complete，product=not_evaluated。

- 通过：保存本次空 ULD 实例的证据，不跨实例/epoch自动复用；下一步单独安排绑定这张地图的合法 native carry 见证，再考虑单箱。
- 未通过：报告剩余 unknown 的三维位置/来源、每视角边际收益、时间花费及首失败边界，区分覆盖、运动、身份、采集问题；不机械扩观测或放宽安全门。
- 本轮不自动连跑 original3、混合序或容量。即使覆盖通过，也没有证明任何箱数上限。
